from legged_description.launch import bringup


def generate_launch_description():
    return bringup('go2_description', 'broadcasters_only')
