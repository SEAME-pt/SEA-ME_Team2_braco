# The joints that arm_driver released and nothing has locked again, published latched on
# /arm/released_joints. Motion is refused while any of them is free.
#
# What arm_driver was asked, not a reading: the arm does not report it. All false when the driver
# starts, also if the arm was left free before.
bool[6] released     # J1..J6, true: moves by hand
