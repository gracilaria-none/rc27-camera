from rgbd_cube_and_tower_arm_fast.bringup import camera_launch


def generate_launch_description():
    return camera_launch(shared=False)
