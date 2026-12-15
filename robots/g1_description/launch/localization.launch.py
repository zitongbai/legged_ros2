from legged_description.launch import perception


def generate_launch_description():
    return perception('g1_description', 'localization')
