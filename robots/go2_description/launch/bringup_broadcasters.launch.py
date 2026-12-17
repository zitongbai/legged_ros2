from legged_description.bringup import bringup


def generate_launch_description():
    return bringup('go2_description', 'broadcasters_only')
