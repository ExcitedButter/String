"""Install exact replay payloads beside their object records, with SHA checks.

No simulation, shell commands, or automatic environment installation.
Public downloads work without credentials. GH_TOKEN/GITHUB_TOKEN is optional.
Offline input: --from-dir /directory/containing/release-assets.
A case may name its own release_tag and install_path (relative to its group);
cases with in_all false (task payloads) install only when named.
Use --root to store payloads in another task tree. Normal online installs
hold only one checked release part at a time, plus the staged files.
"""

from pathlib import Path, PurePosixPath
import argparse, hashlib, json, os, shutil, ssl, tarfile, tempfile, urllib.request, urllib.error, urllib.parse

ROOT = Path(__file__).resolve().parent
API = "https://api.github.com"
try:
    import certifi

    TLS = ssl.create_default_context(cafile=certifi.where())
except ImportError:
    TLS = ssl.create_default_context()


def relative_path(name):
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts or not p.parts:
        raise ValueError("Unsafe payload path: " + name)
    return str(p)


def no_symlink_parents(path, root):
    for p in [path, *path.parents]:
        if p.is_symlink():
            raise ValueError("Symlink in destination: " + str(p))
        if p == root:
            break


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def valid(folder, files):
    for r in files:
        p = folder / r["path"]
        if p.is_symlink() or not p.is_file() or p.stat().st_size != r["bytes"] or sha(p) != r["sha256"]:
            return False
    return True


class PartsReader:
    def __init__(self, paths):
        self.paths = iter(paths)
        self.stream = None

    def read(self, size=-1):
        if size < 0:
            raise ValueError("Bounded stream reads required")
        result = bytearray()
        while len(result) < size:
            if self.stream is None:
                try:
                    self.stream = next(self.paths).open("rb")
                except StopIteration:
                    break
            chunk = self.stream.read(size - len(result))
            if chunk:
                result.extend(chunk)
            else:
                self.stream.close()
                self.stream = None
        return bytes(result)

    def close(self):
        if self.stream:
            self.stream.close()
        if hasattr(self.paths, "close"):
            self.paths.close()


def remote_assets(meta, token, tag=None):
    req = urllib.request.Request(
        API + "/repos/" + meta["repository"] + "/releases/tags/" + (tag or meta["release_tag"]),
        headers={
            "User-Agent": "String_World-object-assets",
            "Accept": "application/vnd.github+json",
            **({"Authorization": "Bearer " + token} if token else {}),
        },
    )
    with urllib.request.urlopen(req, context=TLS, timeout=120) as r:
        release = json.load(r)
    return {x["name"]: x for x in release["assets"]}


def get_part(part, cache, offline, assets, token):
    name = part["name"]
    if relative_path(name) != name or "/" in name:
        raise ValueError("Invalid part name")
    target = cache / name
    if target.is_symlink():
        raise ValueError("Symlink in part cache: " + str(target))
    if target.exists() and target.stat().st_size == part["bytes"] and sha(target) == part["sha256"]:
        return target
    if offline:
        candidate = offline / part["name"]
        if (
            not candidate.is_file()
            or candidate.stat().st_size != part["bytes"]
            or sha(candidate) != part["sha256"]
        ):
            raise ValueError("Missing or invalid offline part: " + str(candidate))
        return candidate
    if callable(assets):
        assets = assets()
    asset = assets.get(part["name"])
    if not asset:
        raise ValueError("Release does not contain " + part["name"])
    req = urllib.request.Request(
        asset["url"],
        headers={
            "User-Agent": "String_World-object-assets",
            "Accept": "application/octet-stream",
            **({"Authorization": "Bearer " + token} if token else {}),
        },
    )
    temporary = target.with_suffix(target.suffix + ".partial")
    if temporary.is_symlink():
        raise ValueError("Symlink in part cache: " + str(temporary))

    # Standard-library redirect handling may carry Authorization to the signed
    # asset host. Strip it for cross-host redirects.
    class SafeRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, req, fp, code, msg, headers, newurl):
            nxt = super().redirect_request(req, fp, code, msg, headers, newurl)
            if (
                nxt
                and urllib.parse.urlsplit(req.full_url).netloc != urllib.parse.urlsplit(newurl).netloc
            ):
                nxt.remove_header("Authorization")
            return nxt

    with (
        urllib.request.build_opener(SafeRedirect, urllib.request.HTTPSHandler(context=TLS)).open(
            req, timeout=300
        ) as r,
        temporary.open("wb") as out,
    ):
        shutil.copyfileobj(r, out, 8 * 1024 * 1024)
    if temporary.stat().st_size != part["bytes"] or sha(temporary) != part["sha256"]:
        raise ValueError("Downloaded part failed SHA: " + part["name"])
    temporary.replace(target)
    return target


def release_parts(parts, cache, args, assets, token):
    """Release each temporary download before acquiring the following part."""
    for part in parts:
        if args.from_dir or args.keep_downloads:
            yield get_part(part, cache, args.from_dir, assets, token)
        else:
            with tempfile.TemporaryDirectory(dir=cache, prefix="part-") as temp:
                yield get_part(part, Path(temp), None, assets, token)


def install(case, row, args, assets, token):
    repository = ROOT / relative_path(row["group"]) if "group" in row else ROOT
    manifest = repository / relative_path(row["files_manifest"])
    no_symlink_parents(manifest, ROOT)
    if sha(manifest) != row["files_manifest_sha256"]:
        raise ValueError("File manifest changed: " + case)
    files = json.loads(manifest.read_text())["files"]
    root = Path(getattr(args, "root", None) or repository).expanduser().resolve()
    relative = relative_path(row.get("install_path", case + "/replay"))
    source_root = repository / relative
    dest = root / relative
    overrides = row.get("repository_overrides", {})
    installed = [{**r, **overrides.get(r["path"], {})} for r in files]
    expected = {relative_path(r["path"]) for r in files}
    if len(expected) != len(files):
        raise ValueError("Duplicate file in manifest: " + case)
    for r in files:
        no_symlink_parents(dest / r["path"], root)
    if set(overrides) - expected:
        raise ValueError("Override not present in payload")
    for name, override in overrides.items():
        source = source_root / relative_path(name)
        no_symlink_parents(source, ROOT)
        if not valid(source_root, [{"path": name, **override}]):
            raise ValueError("Committed metadata override missing or changed: " + str(source))
    if valid(dest, installed):
        print(case + ": already verified")
        return
    if args.verify:
        raise ValueError(case + ": payload missing or changed; run fetch_assets.py first")
    cache = root / ".downloads"
    no_symlink_parents(cache, root)
    cache.mkdir(parents=True, exist_ok=True)
    parts = release_parts(row["parts"], cache, args, assets, token)
    sizes = {x["path"]: x["bytes"] for x in files}
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".replay-install-", dir=dest.parent) as temp:
        stage = Path(temp)
        reader = PartsReader(parts)
        try:
            seen = set()
            with tarfile.open(fileobj=reader, mode="r|") as archive:
                for member in archive:
                    rel = relative_path(member.name)
                    if not member.isfile() or rel not in expected or rel in seen:
                        raise ValueError("Unexpected archive member: " + member.name)
                    if member.size != sizes[rel]:
                        raise ValueError("Invalid member size: " + member.name)
                    seen.add(rel)
                    target = stage / rel
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with archive.extractfile(member) as source, target.open("wb") as out:
                        shutil.copyfileobj(source, out, 8 * 1024 * 1024)
            # The end-of-archive marker may precede a final part containing only padding.
            while reader.read(1024 * 1024):
                pass
        finally:
            reader.close()
        if seen != expected or not valid(stage, files):
            raise ValueError("Unpacked files failed SHA: " + case)
        # Tiny committed metadata corrections override historical payload copies;
        # geometry/state bytes remain governed by the original archive manifest.
        for name in overrides:
            shutil.copy2(source_root / name, stage / name)
        dest.mkdir(exist_ok=True)
        # Existing files must be exact parts of the versioned payload; don't silently
        # replace a user's customized model or state.
        for r in installed:
            target = dest / r["path"]
            if target.exists() and (
                not target.is_file() or target.is_symlink() or sha(target) != r["sha256"]
            ):
                raise ValueError("Existing customized file conflicts: " + str(target))
        for r in installed:
            target = dest / r["path"]
            target.parent.mkdir(parents=True, exist_ok=True)
            if not target.exists():
                shutil.move(stage / r["path"], target)
    if not valid(dest, installed):
        raise ValueError("Installed files failed verification: " + case)
    print(case + ": installed and verified " + str(len(files)) + " files")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("cases", nargs="*")
    p.add_argument("--all", action="store_true")
    p.add_argument("--verify", action="store_true")
    p.add_argument("--from-dir", type=Path)
    p.add_argument("--keep-downloads", action="store_true")
    p.add_argument(
        "--root", type=Path, help="Install or verify under this task root (default: checkout tasks/daily_life/)"
    )
    a = p.parse_args()
    meta = json.loads((ROOT / "downloads.json").read_text())
    selected = [c for c, r in meta["cases"].items() if r.get("in_all", True)] if a.all else a.cases
    selected = ["cell_culture" if c == "pipette" else c for c in selected]
    if not selected:
        p.error("Select one or more tasks, or --all")
    if any(c not in meta["cases"] for c in selected):
        p.error("Unknown replay task")
    token = os.environ.get("GH_TOKEN") or os.environ.get("GITHUB_TOKEN")
    catalogs = {}

    def release(tag):
        def assets():
            if tag not in catalogs:
                catalogs[tag] = remote_assets(meta, token, tag)
            return catalogs[tag]

        return assets

    try:
        for c in selected:
            install(
                c,
                meta["cases"][c],
                a,
                release(meta["cases"][c].get("release_tag", meta["release_tag"])),
                token,
            )
    except urllib.error.HTTPError as e:
        raise SystemExit(
            "GitHub download failed ("
            + str(e.code)
            + "). Check the release tag and API limits. Use --from-dir for offline parts, or set GH_TOKEN for authenticated access."
        )


if __name__ == "__main__":
    main()
