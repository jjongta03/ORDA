# claude_v1: the submission entry point starts the lap-time stack (launch/fast.launch.py, config/fast.yaml).
# Team original: `from hanyang_autonomy.launch_config import stack_description; return stack_description(debug=False)`.
import importlib.util
import os


def generate_launch_description():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fast.launch.py')
    spec = importlib.util.spec_from_file_location('hanyang_fast_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()
