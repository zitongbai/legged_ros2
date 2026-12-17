from legged_description.bringup import perception


def generate_launch_description():
    return perception('g1_description', 'localization')
