import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_URDFS = {
    'g1': 'g1_29dof.urdf',
    'n1': 'N1_raw.urdf',
    'lz01': 'LZ01_Lite_V3.urdf',
    'x1': 'x1.urdf',
}

TRUE_VALUES = {'1', 'true', 'yes', 'on'}


def _as_bool(value):
    return str(value).strip().lower() in TRUE_VALUES


def _select_urdf(model_dir, model_name, urdf_name):
    if urdf_name:
        urdf_path = model_dir / urdf_name
        if not urdf_path.is_file():
            raise FileNotFoundError(
                f"URDF '{urdf_name}' was not found in {model_dir}."
            )
        return urdf_path

    preferred_name = DEFAULT_URDFS.get(model_name)
    if preferred_name:
        preferred_path = model_dir / preferred_name
        if preferred_path.is_file():
            return preferred_path

    urdf_files = sorted(model_dir.glob('*.urdf'))
    if not urdf_files:
        raise FileNotFoundError(
            f"No .urdf file found in {model_dir}. "
            f"Make sure models/{model_name}/ exists and contains a .urdf file."
        )

    return urdf_files[0]


def _find_root_link(robot_xml):
    links = [link.attrib['name'] for link in robot_xml.findall('link') if 'name' in link.attrib]
    child_links = {
        child.attrib['link']
        for joint in robot_xml.findall('joint')
        for child in joint.findall('child')
        if 'link' in child.attrib
    }

    root_links = [link for link in links if link not in child_links]
    if not root_links:
        raise RuntimeError('Could not infer the root link from the URDF.')

    return root_links[0]


def _rewrite_mesh_paths(robot_xml, model_name):
    model_mesh_prefix = f'package://robot_description/models/{model_name}/meshes/'
    shared_hand_prefix = 'package://robot_description/inspire_hand/'

    for mesh in robot_xml.findall('.//mesh'):
        filename = mesh.attrib.get('filename')
        if not filename:
            continue

        normalized = filename.replace('\\', '/').lstrip('./')
        if normalized.startswith(('package://', 'file://', '/')):
            continue
        if normalized.startswith('meshes/'):
            mesh.set('filename', model_mesh_prefix + normalized.removeprefix('meshes/'))
        elif normalized.startswith('inspire_hand/'):
            mesh.set('filename', shared_hand_prefix + normalized.removeprefix('inspire_hand/'))


def _make_rviz_config(rviz_config, fixed_frame):
    with open(rviz_config, 'r', encoding='utf-8') as source:
        config = source.read()

    config = config.replace('Fixed Frame: waist_yaw_link', f'Fixed Frame: {fixed_frame}')
    config = config.replace('Target Frame: pelvis', f'Target Frame: {fixed_frame}')

    fd, generated_path = tempfile.mkstemp(
        prefix='robot_display_',
        suffix='.rviz',
        text=True,
    )
    with os.fdopen(fd, 'w', encoding='utf-8') as target:
        target.write(config)

    return generated_path


def launch_setup(context, *args, **kwargs):
    model_name = LaunchConfiguration('model').perform(context)
    urdf_name = LaunchConfiguration('urdf').perform(context)
    use_gui = _as_bool(LaunchConfiguration('gui').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('rviz').perform(context))

    pkg_dir = get_package_share_directory('robot_description')
    model_dir = Path(pkg_dir) / 'models' / model_name
    if not model_dir.is_dir():
        available_models = sorted(
            path.name for path in (Path(pkg_dir) / 'models').iterdir() if path.is_dir()
        )
        raise FileNotFoundError(
            f"Model '{model_name}' was not found in {model_dir.parent}. "
            f"Available models: {', '.join(available_models)}"
        )

    urdf_path = _select_urdf(model_dir, model_name, urdf_name)
    robot_xml = ET.parse(urdf_path).getroot()
    fixed_frame = _find_root_link(robot_xml)
    _rewrite_mesh_paths(robot_xml, model_name)
    robot_desc = ET.tostring(robot_xml, encoding='unicode')

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': False,
            }],
        )
    ]

    if use_gui:
        nodes.append(
            Node(
                package='robot_bringup',
                executable='joint_state_publisher_gui_editable',
                output='screen',
            )
        )

    if use_rviz:
        rviz_config = os.path.join(
            get_package_share_directory('robot_bringup'), 'rviz', 'display.rviz'
        )
        generated_rviz_config = _make_rviz_config(rviz_config, fixed_frame)
        nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                output='screen',
                arguments=['-d', generated_rviz_config],
            )
        )

    return nodes


def generate_launch_description():
    model_arg = DeclareLaunchArgument(
        'model', default_value='g1',
        description='Robot model folder under robot_description/models.'
    )
    urdf_arg = DeclareLaunchArgument(
        'urdf', default_value='',
        description='URDF file name inside the selected model folder. Empty means auto-select.'
    )
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Start joint_state_publisher_gui.'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Start RViz2.'
    )

    return LaunchDescription([
        model_arg,
        urdf_arg,
        gui_arg,
        rviz_arg,
        OpaqueFunction(function=launch_setup),
    ])
