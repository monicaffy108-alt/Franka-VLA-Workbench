# RoboLab Cartesian controller import

Source: `heinrich-150:/home/heinrich/roboLab`, HEAD
`bc0bed9e9cd2916ad0c6f67697ef931dd80773c6`, fetched 2026-11-02.
The four controller/kinematics files are copied byte-for-byte. The source
checkout contains unrelated working changes; SHA-256 values are in
`source_manifest.json`. No root license file was supplied by that checkout;
this local integration does not grant redistribution rights or relicense it.

RPent wraps this controller outside the realtime callback: seed once, compute
Jacobian at the latched target, integrate bounded deltas in model space,
then hold the resulting absolute joint goal while the follower converges.
The wrapper aligns the original DH terminal frame to the observed active TCP
at the seed and independently checks its geometric Jacobian against the FCI
Jacobian. Alignment does not modify Desk tool, payload or calibration files.
A mismatch rejects planning. The torque loop, original tools and DROID path
are preserved. No ROS, Zenoh, keyboard or plugin dependencies are imported.
