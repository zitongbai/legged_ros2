from legged_description.bringup import bringup


def generate_launch_description():
    return bringup('g1_description', 'broadcasters_only')
