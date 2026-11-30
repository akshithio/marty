# root link, last link, gripper point in the last link's frame (meters), rated torque of each joint (N m).
# limits None means the maker's URDF limits. price is for one arm with its gripper, before shipping and import duty.
ARMS = {
    # total travel measured on a real robot (AlohaminiCartesianLib calibration files); the fold stop is taken as the URDF zero
    'AM-ARM200 (AlohaMini2)': dict(urdf='am_arm200', root='left_Base', tip='left_Fixed_Jaw', offset=(0, 0, 0.10), price=260,
                                   limits=[[-109, 109], [0, 200], [0, 188], [-93, 93], [-84, 84], [-170, 170]],
                                   rated=[1.0, 2.2, 2.2, 1.0, 1.0, 1.0]),
    'HumanaOpen': dict(urdf='humanaopen', root='torso', tip='left_arm_wrist_yaw_link', offset=(0.11, 0, 0), price=None, rated=[1.0] * 7),
    'AhaRobot arm': dict(urdf='astra', root='link_l1', tip='link_l6', offset=(0, 0, 0.195), price=None, rated=[2.0] * 5),
    'Maker Arm': dict(urdf='makerarm', root='base_link', tip='link_007', offset=(0, 0, -0.1696), price=999, rated=[5, 6, 6, 5, 5, 5]),
    'reBot B601-DM': dict(urdf='rebot_dm', root='base_link', tip='link6', offset=(0, 0, 0.15539), price=1267, rated=[9, 9, 9, 3, 3, 3]),
    'reBot B601-RS': dict(urdf='rebot_rs', root='base_link', tip='link6', offset=(0, 0, 0.16621), price=1699, rated=[11, 11, 11, 5, 5, 5]),
    # Unitree publishes peak torque only (60, 33 and 10). On a real robot the shoulder turn motor reached 84 C carrying 4 of its 33
    # (unitree_robotskills r1d_sandwich EXPERIENCE.md), so every joint is taken as good for 4/33 of its peak.
    'Unitree R1-7a': dict(urdf='r17a_dex1', root='base_link', tip='dex1_base_link', offset=(0.1283, 0, 0), price=1050,
                          rated=[7.3, 7.3, 4, 4, 4, 1.2, 1.2]),
    # the same arm without the gripper, with an Aero Hand Open. the hand pinches about 16 cm past the wrist plate and is twice as thick as a gripper
    'Unitree R1-7a, five-finger hand': dict(urdf='r17a_aero', root='base_link', tip='aero_hand', offset=(0.16, 0, -0.04), price=1207, thick=0.045,
                                            rated=[7.3, 7.3, 4, 4, 4, 1.2, 1.2]),
    'OpenArm 2': dict(urdf='openarm2', root='openarm_left_base_link', tip='openarm_left_ee_base_link', offset=(0, 0, -0.16), price=1311,
                      rated=[20, 20, 9, 9, 3, 3, 3]),
    'YAM': dict(urdf='yam', root='base', tip='gripper', offset=(0, 0, 0.1347), price=2999, rated=[9, 9, 9, 3, 3, 3]),
    'YAM 7-axis': dict(urdf='yam7', root='base', tip='gripper', offset=(-0.16, 0, 0), price=None, rated=[20, 20, 9, 9, 9, 3, 3]),
    'BIG YAM': dict(urdf='bigyam', root='base', tip='gripper', offset=(0, 0, 0.1347), price=4999, rated=[20, 20, 20, 9, 3, 3]),
}

# whole robots, with the maker's own shoulder position. heights and depth are read off the URDF and the published size.
ROBOTS = {
    'AlohaMini2, stock': dict(ARMS['AM-ARM200 (AlohaMini2)'], body=(0.274, 0.874, 0.19), half_width=0.187),
    'AlohaMini2 with the tall rail, arms left 19 cm back': dict(ARMS['AM-ARM200 (AlohaMini2)'], body=(0.35, 1.45, 0.19), half_width=0.187),
    'R1-7a arms at a fixed 1.05 m': dict(ARMS['Unitree R1-7a'], body=(1.05, 1.06, 0.05), half_width=0.18),
    'R1-7a arms at a fixed 1.25 m': dict(ARMS['Unitree R1-7a'], body=(1.25, 1.26, 0.05), half_width=0.18),
    'Maker Arms at a fixed 1.25 m': dict(ARMS['Maker Arm'], body=(1.25, 1.26, 0.05), half_width=0.18),
    'reBot B601-DM arms at a fixed 1.25 m': dict(ARMS['reBot B601-DM'], body=(1.25, 1.26, 0.05), half_width=0.18),
    'Unitree R1-A7-D': dict(ARMS['Unitree R1-7a'], urdf='r1d', root='waist_yaw_link', tip='left_dex1_base_link', offset=(0.1283, 0, 0),
                            extra_mass=0, body=(0.52, 1.37, 0.17), half_width=0.086, as_built=0),
    'HumanaOpen, whole robot': dict(ARMS['HumanaOpen'], body=(1.06, 1.26, 0.05), half_width=0.115),
    'AhaRobot, whole robot': dict(ARMS['AhaRobot arm'], body=(0.227, 1.427, 0.10), half_width=0.065, as_built=90),
}
