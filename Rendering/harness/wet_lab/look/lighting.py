"""A cool bench lighting rig for Blender 4.3 Cycles. No device selection or I/O."""
from dataclasses import dataclass
from math import isfinite, radians


@dataclass(frozen=True)
class Surface:
    """Scene-linear reflectance and Principled BSDF parameters."""
    rgb: tuple
    roughness: float
    metal: float = 0.
    ior: float = 1.5
    transmission: float = 0.
    coat: float = 0.
    anisotropy: float = 0.


SURFACES = {
    "brushed": Surface((.52, .55, .58), .265, 1., anisotropy=.52),
    "polished": Surface((.57, .60, .64), .143, 1., anisotropy=.14),
    "alloy": Surface((.47, .51, .56), .32, 1., anisotropy=.26),
    "graphite": Surface((.045, .056, .071), .28, .85, coat=.08),
    "shell": Surface((.37, .414, .44), .265, ior=1.48, coat=.19),
    "enamel": Surface((.33, .381, .408), .322, ior=1.51, coat=.14),
    "cabinet": Surface((.125, .198, .23), .36, ior=1.47, coat=.09),
    "rubber": Surface((.015, .021, .026), .56, ior=1.46),
    "glass": Surface((.968, .991, 1.), .038, ior=1.473, transmission=1.),
    "clear_polymer": Surface((.966, .981, .989), .115, ior=1.49, transmission=1.),
}


@dataclass(frozen=True)
class Panel:
    """Position, aim and dimensions in metres relative to the bench centre."""
    name: str
    position: tuple
    aim: tuple
    width: float
    height: float
    watts: float
    color: tuple
    roll: float = 0.


PANELS = (
    Panel("Soft key", (-.86, -.62, 1.32), (0, 0, .16), 1.24, .65, 12.4, (.81, .92, 1.), -18),
    Panel("Rear strip", (.25, .78, 1.07), (0, -.17, .15), 1.41, .148, 7.2, (.70, .85, 1.), 6),
    Panel("White edge", (.88, -.05, .66), (0, 0, .19), .085, .90, 3.8, (1., .963, .91)),
    Panel("Cool edge", (-.91, .16, .62), (0, 0, .1), .12, .88, 3.6, (.62, .81, 1.)),
    Panel("Camera fill", (.25, -1.14, .61), (0, 0, .12), .8, .53, 3.2, (.83, .93, 1.)),
    Panel("Room wash", (-.15, .22, 1.38), (0, 1.59, .62), 1.74, .5, 8., (.65, .82, 1.)),
)


def surface(role, units_per_metre=1.):
    """Create one material. The brush axis follows object-local X."""
    import bpy
    spec = SURFACES[role]
    mat = bpy.data.materials.new("Bench / " + role)
    mat.use_nodes = True
    mat.diffuse_color = (*spec.rgb, 1.)
    tree = mat.node_tree
    shader = next(n for n in tree.nodes if n.type == "BSDF_PRINCIPLED")
    for socket, value in {
        "Base Color": (*spec.rgb, 1.), "Roughness": spec.roughness, "Metallic": spec.metal,
        "IOR": spec.ior, "Transmission Weight": spec.transmission, "Coat Weight": spec.coat,
        "Coat Roughness": .18, "Anisotropic": spec.anisotropy,
    }.items():
        shader.inputs[socket].default_value = value
    if role == "brushed":
        coord = tree.nodes.new("ShaderNodeTexCoord")
        stretch = tree.nodes.new("ShaderNodeVectorMath")
        stretch.operation = "MULTIPLY"
        stretch.inputs[1].default_value = tuple(k/units_per_metre for k in (16., 1650., 1650.))
        grain = tree.nodes.new("ShaderNodeTexNoise")
        grain.inputs["Scale"].default_value = 1.
        grain.inputs["Detail"].default_value = 2.
        rough = tree.nodes.new("ShaderNodeMapRange")
        rough.inputs["To Min"].default_value = spec.roughness-.055
        rough.inputs["To Max"].default_value = spec.roughness+.055
        bump = tree.nodes.new("ShaderNodeBump")
        bump.inputs["Distance"].default_value = .000008 * units_per_metre
        bump.inputs["Strength"].default_value = .18
        link = tree.links.new
        link(coord.outputs["Object"], stretch.inputs[0])
        link(stretch.outputs[0], grain.inputs["Vector"])
        link(grain.outputs["Fac"], rough.inputs["Value"])
        link(rough.outputs[0], shader.inputs["Roughness"])
        link(grain.outputs["Fac"], bump.inputs["Height"])
        link(bump.outputs["Normal"], shader.inputs["Normal"])
        for n, xy in zip((coord, stretch, grain, rough, bump),
                         ((-1350, 0), (-1120, 0), (-910, 0), (-640, 170), (-640, -180))):
            n.location = xy
    return mat


def geometry(scene):
    """Include nested collection instances without applying any transforms."""
    seen = set()
    pending = list(scene.objects)
    while pending:
        obj = pending.pop()
        if obj in seen:
            continue
        seen.add(obj)
        if obj.instance_collection:
            pending.extend(obj.instance_collection.all_objects)
        if obj.type == "MESH":
            yield obj


def optics(scene, exposure=-.5, contrast="AgX - Medium High Contrast"):
    """Control the display shoulder and reflection paths. Preserve lens and focus keys."""
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = contrast
    scene.view_settings.exposure = exposure
    scene.view_settings.gamma = 1.
    scene.cycles.max_bounces = 10
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 5
    scene.cycles.transmission_bounces = 8
    scene.cycles.transparent_max_bounces = 12
    scene.cycles.blur_glossy = .22
    scene.cycles.sample_clamp_indirect = 6.
    scene.cycles.sample_clamp_direct = 0.


def apply(scene, resolve=None, *, origin=(0., 0., 0.), units_per_metre=None,
          exposure=-.5, power=1., hide_existing=True):
    """Apply once to a disposable scene, returning a JSON-compatible inventory.

    resolve(object, material, slot_index) returns a SURFACES key or None.
    Only explicitly selected slots are replaced. Unmapped logos, emissive panels,
    absorption volumes and glass retain their existing shader graphs.
    """
    import bpy
    from mathutils import Vector
    scale = 1. / scene.unit_settings.scale_length if units_per_metre is None else units_per_metre
    if not all(isfinite(n) for n in (scale, power, exposure, *origin)) or min(scale, power) <= 0:
        raise ValueError("Expected a finite origin and exposure and positive scale and power")
    if scene.get("bench_lighting"):
        raise ValueError("Use a fresh scene for a new light pass")
    if resolve is None:
        def resolve(obj, mat, index):
            return obj.get("bench_role") or (mat.get("bench_role") if mat else None)
    assignments = []
    for obj in geometry(scene):
        for i, slot in enumerate(obj.material_slots):
            role = resolve(obj, slot.material, i)
            if role is None:
                continue
            if role not in SURFACES or obj.library:
                raise ValueError(f"Unsupported material role or linked object at {obj.name}[{i}]")
            assignments.append((slot, role))
    paints, counts = {}, {}
    for slot, role in assignments:
        if role not in paints:
            paints[role] = surface(role, scale)
        slot.link = "OBJECT"
        slot.material = paints[role]
        counts[role] = counts.get(role, 0)+1
    if hide_existing:
        for obj in scene.objects:
            if obj.type == "LIGHT":
                obj.hide_render = True
    scene.world = bpy.data.worlds.new("Bench / ambient")
    scene.world.use_nodes = True
    bg = next(n for n in scene.world.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs["Color"].default_value = (.51, .68, .84, 1.)
    bg.inputs["Strength"].default_value = .087
    lights = bpy.data.collections.new("Bench / strip lights")
    scene.collection.children.link(lights)
    for p in PANELS:
        lamp = bpy.data.lights.new("Bench / " + p.name, "AREA")
        lamp.shape = "RECTANGLE"
        lamp.size, lamp.size_y = p.width*scale, p.height*scale
        lamp.energy = p.watts * scale**2 * power
        lamp.color = p.color
        obj = bpy.data.objects.new(lamp.name, lamp)
        lights.objects.link(obj)
        obj.location = Vector(origin) + Vector(p.position)*scale
        rotation = (Vector(p.aim)-Vector(p.position)).to_track_quat("-Z", "Y").to_euler()
        rotation.rotate_axis("Z", radians(p.roll))
        obj.rotation_euler = rotation
    optics(scene, exposure)
    scene["bench_lighting"] = True
    return dict(replaced_slots=counts, panels=len(PANELS), exposure=exposure,
                units_per_metre=scale, power=power, world=scene.world.name)
