#!/usr/bin/env python3
"""Headless Blender renders of the Beethoven 11 casing, nozzle, and oil system."""
import math
import os

import bpy
from mathutils import Vector

ROOT = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(ROOT, "renders", "assembly_preview.stl")
OUT = os.path.join(ROOT, "renders")

# Engine is modelled in millimetres. Display in a convenient scene scale.
SCALE = 0.001  # mm -> m


def clear_scene():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    for block in (bpy.data.meshes, bpy.data.materials, bpy.data.cameras, bpy.data.lights):
        for item in list(block):
            block.remove(item)


def make_material(name, color, metallic=0.35, roughness=0.42):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def look_at(obj, target):
    direction = Vector(target) - obj.location
    obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()


def setup_world():
    world = bpy.data.worlds.new("World")
    bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.035, 0.04, 0.05, 1.0)
    bg.inputs[1].default_value = 1.0


def add_lights():
    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = 3.2
    sun_obj = bpy.data.objects.new("sun", sun)
    bpy.context.collection.objects.link(sun_obj)
    sun_obj.rotation_euler = (math.radians(48), math.radians(15), math.radians(35))

    fill = bpy.data.lights.new("fill", "AREA")
    fill.energy = 250
    fill.size = 4.0
    fill_obj = bpy.data.objects.new("fill", fill)
    bpy.context.collection.objects.link(fill_obj)
    fill_obj.location = (2.4, -3.2, 1.6)

    rim = bpy.data.lights.new("rim", "AREA")
    rim.energy = 180
    rim.size = 3.0
    rim_obj = bpy.data.objects.new("rim", rim)
    bpy.context.collection.objects.link(rim_obj)
    rim_obj.location = (-2.8, 2.2, 2.4)

    belly = bpy.data.lights.new("belly", "AREA")
    belly.energy = 420
    belly.size = 5.0
    belly_obj = bpy.data.objects.new("belly", belly)
    bpy.context.collection.objects.link(belly_obj)
    belly_obj.location = (0.4, -2.4, -4.2)
    belly_obj.rotation_euler = (math.radians(180), 0.0, 0.0)


def render_view(name, location, target, lens=50):
    cam_data = bpy.data.cameras.new(name)
    cam_data.lens = lens
    cam_data.clip_end = 100.0
    cam = bpy.data.objects.new(name, cam_data)
    bpy.context.collection.objects.link(cam)
    cam.location = location
    look_at(cam, target)
    bpy.context.scene.camera = cam
    path = os.path.join(OUT, f"{name}.png")
    bpy.context.scene.render.filepath = path
    bpy.ops.render.render(write_still=True)
    print("wrote", path)
    bpy.data.objects.remove(cam, do_unlink=True)
    bpy.data.cameras.remove(cam_data)


def main():
    os.makedirs(OUT, exist_ok=True)
    clear_scene()
    setup_world()
    add_lights()

    bpy.ops.wm.stl_import(filepath=STL)
    obj = bpy.context.selected_objects[0]
    obj.scale = (SCALE, SCALE, SCALE)
    # CAD: Z along the engine, +Y up. Rotate so Blender +Z is 12 o'clock
    # and the engine axis runs along Blender -Y.
    obj.rotation_euler = (math.radians(90), 0.0, 0.0)
    bpy.context.view_layer.update()
    obj.data.materials.append(make_material("engine", (0.62, 0.64, 0.67), metallic=0.55, roughness=0.38))

    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1600
    scene.render.resolution_y = 1000
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = "PNG"

    # After the 90 deg X rotation: CAD (x, y, z) -> Blender (x, -z, y)
    # Engine axis runs along Blender -Y, 12 o'clock is Blender +Z, 6 o'clock is Blender -Z.
    mid = Vector((0.0, -2.72, 0.0))

    render_view("iso", (6.8, 1.6, 4.6), mid, lens=40)
    render_view("side", (9.2, -2.72, 0.35), mid, lens=45)
    render_view("underside_oil_corridor", (1.1, -2.3, -8.6), Vector((0.0, -2.4, -0.55)), lens=36)


if __name__ == "__main__":
    main()
