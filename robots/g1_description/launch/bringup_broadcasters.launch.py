from legged_description.launch import bringup


def generate_launch_description():
    return bringup('g1_description', 'broadcasters_only')
