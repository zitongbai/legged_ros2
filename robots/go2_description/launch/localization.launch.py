from legged_description.bringup import perception


def generate_launch_description():
    return perception('go2_description', 'localization')
