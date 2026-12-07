# Copyright 2026 FZI Forschungszentrum Informatik
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
from math import sqrt

import launch_pytest
import pytest
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from manipulation_pipeline_interfaces.msg import ToolCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import Header


@launch_pytest.fixture(scope="module")
def launch_description():
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("manipulation_pipeline_tests"),
                                "launch",
                                "single_ur.launch.py",
                            ]
                        )
                    ]
                )
            ),
            ReadyToTest(),
        ]
    )


@pytest.mark.launch(fixture=launch_description)
def test_move_to_named_pose(mapi_client):
    mapi_client.move_to_named_pose(pose_name="home", joint_group="ur")
    mapi_client.move_to_named_pose_expect_abort(
        pose_name="non_existent_pose", joint_group="ur"
    )
    mapi_client.move_to_named_pose(pose_name="test_1", joint_group="ur")
    mapi_client.move_to_named_pose_expect_abort(
        pose_name="home", joint_group="none_existent_group"
    )
    mapi_client.move_to_named_pose(pose_name="test_2", joint_group="ur")


@pytest.mark.launch(fixture=launch_description)
def test_move_to_pose(mapi_client):
    mapi_client.move_to_pose(
        pose=PoseStamped(
            header=Header(frame_id="world"),
            pose=Pose(
                position=Point(y=0.7, z=0.5),
                orientation=Quaternion(x=-sqrt(2) / 2, w=sqrt(2) / 2),
            ),
        )
    )
    mapi_client.move_to_pose(
        pose=PoseStamped(
            header=Header(frame_id="ur_base_link"),
            pose=Pose(
                position=Point(x=0.6, z=0.5),
                orientation=Quaternion(x=-1.0, w=0.0),
            ),
        )
    )


@pytest.mark.launch(fixture=launch_description)
def test_execute_path(mapi_client):
    mapi_client.move_to_named_pose(pose_name="test_path", joint_group="ur")
    mapi_client.execute_path(
        path_frame="ur_base_link",
        path=[
            Pose(
                position=Point(x=0.0, y=-0.25, z=0.5),
                orientation=Quaternion(y=1.0, w=0.0),
            )
        ],
    )

    # Cartesian path leads through obstacle sphere and should fail
    mapi_client.move_to_named_pose(pose_name="test_path", joint_group="ur")
    mapi_client.execute_path_expect_abort(
        path_frame="ur_base_link",
        path=[
            Pose(
                position=Point(x=-0.5, y=0.25, z=0.5),
                orientation=Quaternion(y=1.0, w=0.0),
            )
        ],
    )


@pytest.mark.launch(fixture=launch_description)
def test_actuate_tool(mapi_client):
    # Move grippper
    mapi_client.actuate_tool(
        command=ToolCommand(
            command=ToolCommand.COMMAND_JOINT,
            joint_cmd=JointState(name=["gripper"], position=[0.1]),
        )
    )
    mapi_client.actuate_tool(
        command=ToolCommand(
            command=ToolCommand.COMMAND_JOINT,
            joint_cmd=JointState(name=["gripper"], position=[0.0]),
        )
    )

    # Dwell
    mapi_client.actuate_tool(
        command=ToolCommand(command=ToolCommand.COMMAND_DWELL, dwell_duration=1.0)
    )


@pytest.mark.launch(fixture=launch_description)
def test_pick_place(mapi_client):
    assert mapi_client.spawn_object(
        name="box",
        path="package://manipulation_pipeline_tests/meshes/test_box.stl",
        pose=PoseStamped(
            header=Header(frame_id="ur_base_link"),
            pose=Pose(position=Point(x=0.5), orientation=Quaternion(x=1.0, w=0.0)),
        ),
    ).success

    # Open gripper before grasping, as there otherwise is a collision with the jaw
    mapi_client.actuate_tool(
        command=ToolCommand(
            command=ToolCommand.COMMAND_JOINT,
            joint_cmd=JointState(name=["gripper"], position=[0.1]),
        )
    )

    mapi_client.grasp(
        object_name="box",
        tip="gripper_tip",
        grasp_action=ToolCommand(
            command=ToolCommand.COMMAND_JOINT,
            joint_cmd=JointState(name=["gripper"], position=[0.05]),
        ),
    )

    mapi_client.place(
        pose=PoseStamped(
            header=Header(frame_id="ur_base_link"),
            pose=Pose(
                position=Point(x=0.5, y=0.1), orientation=Quaternion(x=1.0, w=0.0)
            ),
        ),
        release_action=ToolCommand(
            command=ToolCommand.COMMAND_JOINT,
            joint_cmd=JointState(name=["gripper"], position=[0.1]),
        ),
    )
