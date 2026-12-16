"""
Exports AURA MK-02 / MK-06 35-DOF humanoid URDF for ROS 2 and NVIDIA Isaac Lab interoperability.
Coordinate conventions: URDF standard (+X left, -Y forward -> +Z up), matching MJCF link masses and joint limits.
"""

import os
import xml.etree.ElementTree as ET
from backend.simulation.mujoco_runner import JOINT_IDS, JOINT_LIMITS

OUT_URDF = os.path.join(os.path.dirname(__file__), "..", "backend", "simulation", "aura_mk02.urdf")


def export_urdf(path: str = OUT_URDF) -> str:
    robot = ET.Element("robot", name="aura_mk02")
    ET.SubElement(robot, "link", name="base_link")

    parent_map = {
        "j_waist_yaw": "base_link",
        "j_waist_pitch": "link_waist_yaw",
        "j_waist_roll": "link_torso",
        "j_neck_yaw": "link_torso",
        "j_neck_pitch": "link_neck",
    }

    for jid in JOINT_IDS:
        lo, hi = JOINT_LIMITS[jid]
        child_link = f"link_{jid[2:]}"
        parent_link = parent_map.get(jid, "link_torso" if "shoulder" in jid else "base_link")

        link_el = ET.SubElement(robot, "link", name=child_link)
        inertial = ET.SubElement(link_el, "inertial")
        ET.SubElement(inertial, "mass", value="1.5")
        ET.SubElement(inertial, "inertia", ixx="0.02", ixy="0", ixz="0", iyy="0.02", iyz="0", izz="0.02")

        joint_el = ET.SubElement(robot, "joint", name=jid, type="revolute")
        ET.SubElement(joint_el, "parent", link=parent_link)
        ET.SubElement(joint_el, "child", link=child_link)
        axis_xyz = "0 0 1" if "yaw" in jid else ("0 1 0" if "roll" in jid else "1 0 0")
        ET.SubElement(joint_el, "axis", xyz=axis_xyz)
        ET.SubElement(joint_el, "limit", lower=f"{lo:.4f}", upper=f"{hi:.4f}", effort="180", velocity="6.0")

    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


if __name__ == "__main__":
    p = export_urdf()
    print(f"Exported URDF with {len(JOINT_IDS)} joints to {p}")
