"""Keep the public console script and module on the same parser."""
from .__main__ import main

if __name__ == "__main__":
    raise SystemExit(main())
