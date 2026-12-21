# Third-party notices

## visose/Robots

The spherical-wrist IK in `robots_solver.py` is a Python port of:

- `src/Robots/Kinematics/SphericalWristKinematics.cs`
- `src/Robots/Manufacturers/KUKA/Kuka.cs`

from <https://github.com/visose/Robots>.

The upstream solver notes that it was adapted from
<https://github.com/Jmeyer1292/opw_kinematics>.

Robots is distributed under the MIT License:

```text
MIT License

Copyright (c) 2015 Robots Authors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## KUKA KR 10 R1100-2 robot description

The kinematic chain and joint limits in `../robot-assets/kr10_r1100_2.json` are derived
from KUKA's `kuka_ros/kuka_robot_descriptions` package:

<https://github.com/kuka-ros/kuka_robot_descriptions>

`kuka_agilus_support` is licensed under Apache-2.0, Copyright KUKA Hungaria
Kft. The original URDF copyright and license notices remain with the upstream
project.

