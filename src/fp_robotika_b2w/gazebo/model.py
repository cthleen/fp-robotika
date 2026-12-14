"""Convert the supplied B2W + Piper USD into a Gazebo flat-ground world."""

from math import isfinite, pi, radians
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics


AXES = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}


def element(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if value is not None:
        node.text = str(value) if np.isscalar(value) else " ".join(f"{x:.10g}" for x in value)
    return node


def pose(node, transform, **attributes):
    rotation = transform.ExtractRotationQuat().GetNormalized()
    element(node, "pose", (*transform.ExtractTranslation(), *rotation.GetImaginary(),
                          rotation.GetReal()), rotation_format="quat_xyzw", **attributes)


def transform_at(translation, rotation):
    return Gf.Matrix4d().SetTransform(Gf.Rotation(Gf.Quatd(rotation)), Gf.Vec3d(translation))


def relative_transform(cache, prim, link):
    return cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(link).GetInverse()


def mesh_points(mesh, transform):
    matrix = np.array(transform)
    return np.asarray(mesh.GetPointsAttr().Get()) @ matrix[:3, :3] + matrix[3, :3]


def write_visual_mesh(mesh, transform, path, material):
    points = mesh_points(mesh, transform)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    if np.all(counts == 3):
        faces = indices.reshape(-1, 3)
    else:
        polygons = np.split(indices, np.cumsum(counts)[:-1])
        faces = np.array([(face[0], face[i], face[i + 1])
                          for face in polygons for i in range(1, len(face) - 1)])
    if len(points) > 100_000:
        # The base CAD mesh has 1.65 million vertices. Weld nearby vertices for the GUI.
        _, unique, mapping = np.unique(np.rint(points / 0.004).astype(np.int32),
                                        axis=0, return_index=True, return_inverse=True)
        points = points[unique]
        faces = mapping[faces]
        faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2])
                      & (faces[:, 2] != faces[:, 0])]
    reverse = mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded
    if reverse != (transform.GetDeterminant3() < 0):
        faces = faces[:, ::-1]
    with path.open("w") as out:
        out.write(f"mtllib b2w.mtl\nusemtl {material}\n")
        np.savetxt(out, points, fmt="v %.6f %.6f %.6f")
        np.savetxt(out, faces + 1, fmt="f %d %d %d")


def friction(collision):
    ode = element(element(element(collision, "surface"), "friction"), "ode")
    element(ode, "mu", 1.0)
    element(ode, "mu2", 1.0)


def add_geometry(link_node, link, cache, directory, show_visuals):
    visual_root = link.GetChild("visuals")
    meshes = []
    if visual_root:
        meshes = [UsdGeom.Mesh(prim) for prim in Usd.PrimRange(visual_root, Usd.TraverseInstanceProxies())
                  if prim.IsA(UsdGeom.Mesh)]
    wheel = link.GetName().endswith("_foot")
    if wheel:
        # Cylindrical tread with dimensions measured in the wheel's USD link frame.
        mesh, = meshes
        points = mesh_points(mesh, relative_transform(cache, mesh.GetPrim(), link))
        lower, upper = points.min(axis=0), points.max(axis=0)
        wheel_center = (lower + upper) / 2
        collision = element(link_node, "collision", name="tread")
        element(collision, "pose", (*wheel_center, pi / 2, 0, 0))
        cylinder = element(element(collision, "geometry"), "cylinder")
        element(cylinder, "radius", np.mean((upper - lower)[[0, 2]]) / 2)
        element(cylinder, "length", upper[1] - lower[1])
        friction(collision)

    collision_root = link.GetChild("collisions")
    if collision_root and collision_root.HasAPI(UsdPhysics.CollisionAPI):
        for prim in Usd.PrimRange(collision_root, Usd.TraverseInstanceProxies()):
            if not (prim.IsA(UsdGeom.Cube) or prim.IsA(UsdGeom.Capsule)):
                continue
            collision = element(link_node, "collision", name=prim.GetParent().GetName())
            transform = relative_transform(cache, prim, link)
            factors = Gf.Transform(transform)
            pose(collision, transform_at(factors.GetTranslation(), factors.GetRotation().GetQuat()))
            geometry = element(collision, "geometry")
            if prim.IsA(UsdGeom.Cube):
                size = UsdGeom.Cube(prim).GetSizeAttr().Get() * np.abs(np.array(factors.GetScale()))
                element(element(geometry, "box"), "size", size)
            else:
                shape = UsdGeom.Capsule(prim)
                if shape.GetAxisAttr().Get() != "Z":
                    raise ValueError(f"Expected a Z-axis capsule at {prim.GetPath()}")
                capsule = element(geometry, "capsule")
                element(capsule, "radius", shape.GetRadiusAttr().Get())
                element(capsule, "length", shape.GetHeightAttr().Get())
            friction(collision)

    if show_visuals:
        for index, mesh in enumerate(meshes):
            path = directory / f"{link.GetName()}_{index}.obj"
            write_visual_mesh(mesh, relative_transform(cache, mesh.GetPrim(), link), path,
                              "tread" if wheel else "body")
            visual = element(link_node, "visual", name=f"visual_{index}")
            element(element(element(visual, "geometry"), "mesh"), "uri", path.as_uri())


def add_robot(world, usd_path, directory, robot_cfg, motors, show_visuals):
    stage = Usd.Stage.Open(str(usd_path))
    root = stage.GetDefaultPrim()
    cache = UsdGeom.XformCache()
    model = element(world, "model", name="b2w_piper", canonical_link="base_link")
    element(model, "self_collide", "false")
    element(model, "pose", (*robot_cfg["init_state"]["pos"], 0, 0, 0))
    joints = [UsdPhysics.Joint(prim) for prim in Usd.PrimRange(root) if prim.IsA(UsdPhysics.Joint)]
    child_frames = {}
    limits = {}
    for joint in joints:
        prim = joint.GetPrim()
        name = prim.GetName()
        parent_path, = joint.GetBody0Rel().GetTargets()
        child_path, = joint.GetBody1Rel().GetTargets()
        parent_frame = transform_at(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get())
        child_frame = transform_at(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get())
        child_frames[child_path.name] = parent_path.name, child_frame.GetInverse() * parent_frame
        # The policy drives the legs and wheels. The Piper stays at its default joint angles.
        joint_node = element(model, "joint", name=name, type="revolute" if name in motors else "fixed")
        element(joint_node, "parent", parent_path.name)
        element(joint_node, "child", child_path.name)
        pose(joint_node, child_frame)
        if name in motors:
            revolute = UsdPhysics.RevoluteJoint(prim)
            axis = element(joint_node, "axis")
            element(axis, "xyz", AXES[revolute.GetAxisAttr().Get()])
            low = radians(revolute.GetLowerLimitAttr().Get())
            high = radians(revolute.GetUpperLimitAttr().Get())
            limits[name] = low, high
            limit = element(axis, "limit")
            if isfinite(low):
                element(limit, "lower", low)
            if isfinite(high):
                element(limit, "upper", high)
            element(limit, "effort", motors[name]["effort_limit_sim"])
            element(limit, "velocity", motors[name]["velocity_limit_sim"])
            element(element(axis, "dynamics"), "friction", motors[name]["friction"])

    for prim in root.GetChildren():
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        name = prim.GetName()
        link = element(model, "link", name=name)
        if name != "base_link":
            parent, transform = child_frames[name]
            pose(link, transform, relative_to=parent)
        mass = UsdPhysics.MassAPI(prim)
        inertial = element(link, "inertial")
        pose(inertial, transform_at(mass.GetCenterOfMassAttr().Get(), mass.GetPrincipalAxesAttr().Get()))
        element(inertial, "mass", mass.GetMassAttr().Get())
        inertia = element(inertial, "inertia")
        for axis, value in zip("xyz", mass.GetDiagonalInertiaAttr().Get(), strict=True):
            element(inertia, "i" + axis * 2, value)
        add_geometry(link, prim, cache, directory, show_visuals)
    return limits


def write_world(directory, usd_path, env, motors, show_visuals, world_file=None):
    sdf = ET.parse(world_file).getroot() if world_file else ET.Element("sdf", version="1.10")
    if world_file:
        world = sdf.find("world")
        world.find("physics/max_step_size").text = str(env["sim"]["dt"])
    else:
        world = element(sdf, "world", name="b2w_flat")
        element(world, "gravity", env["sim"]["gravity"])
        physics = element(world, "physics", name="physics", type="dart")
        element(physics, "max_step_size", env["sim"]["dt"])
        element(physics, "real_time_factor", 1)
        ground = element(world, "model", name="ground")
        element(ground, "static", "true")
        link = element(ground, "link", name="ground")
        for tag in ("collision", "visual") if show_visuals else ("collision",):
            node = element(link, tag, name=tag)
            plane = element(element(node, "geometry"), "plane")
            element(plane, "normal", (0, 0, 1))
            element(plane, "size", (250, 250))
            if tag == "collision":
                friction(node)
            else:
                element(element(node, "material"), "diffuse", (0.35, 0.38, 0.4, 1))
    systems = {"physics": "Physics"}
    if show_visuals:
        systems.update({"user-commands": "UserCommands", "scene-broadcaster": "SceneBroadcaster"})
        (directory / "b2w.mtl").write_text(
            "newmtl body\nKa 0.38 0.40 0.45\nKd 0.55 0.57 0.62\n"
            "newmtl tread\nKa 0.10 0.12 0.14\nKd 0.15 0.17 0.19\n"
        )
    for filename, name in systems.items():
        element(world, "plugin", filename=f"gz-sim-{filename}-system",
                name=f"gz::sim::systems::{name}")
    if world.find("light") is None:
        light = element(world, "light", name="sun", type="directional")
        element(light, "direction", (-0.5, 0.2, -1))
        element(light, "diffuse", (0.8, 0.8, 0.8, 1))
        element(light, "cast_shadows", "true")
    limits = add_robot(world, usd_path, directory, env["scene"]["robot"], motors, show_visuals)
    file = Path(directory) / "world.sdf"
    ET.indent(sdf)
    ET.ElementTree(sdf).write(file, encoding="utf-8")
    return file, limits
