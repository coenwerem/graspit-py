"""Compute a Barrett cube grasp using the models in the Docker image."""
from graspit_py.core.bindings import Grasp, World, initialize

initialize()
world = World()
if not world.load_robot("/opt/graspit/models/robots/Barrett/Barrett.xml"):
    raise RuntimeError("Could not load the Barrett Hand")
if not world.load_graspable_body("/opt/graspit/models/objects/cube.xml"):
    raise RuntimeError("Could not load the cube")
world.place_graspable_body_relative_to_hand(0, 0, 0, 100)  # millimeters
world.auto_grasp(render_it=False, speed_factor=0.8, stop_at_contact=False)
grasp = Grasp(world, 0)
if not grasp.compute():
    raise RuntimeError("Closure did not produce a grasp for quality evaluation")
contacts = list(grasp.object_contact_geometry())
print("Object contacts:", len(contacts))
print("Native Ferrari–Canny epsilon:", grasp.epsilon_quality())
