# GeoFog GPC to Odom Frame of Reference Difference Node

This node publishes the difference between the GeoFog's estimate of the
location of the robot and the estimate in the Odom frame.

At the time of this writing, this code is believed to be feature
complete, *but is completely untested!*  Test and verify that it works as
expected before you use it!

## Original code and original license

The node is based on the template at
https://github.com/thirdcat/ros2_node_template.

The original license is as follows:

```
Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```

## Preliminaries

You will need the following installed and working correctly on your system
before you can compile and run this node:

* ROS 2 (humble)
* Required library dependencies:
    * Boost
    * Eigen
* Optional library dependencies:
    * Ceres Solver
    * OpenMP
    * PCL

**NOTE:** The optional library dependencies are probably not needed at all.
I've included them only because I've heard rumors that we'll need PCL in this
node eventually.  They are all commented out within the CMakeLists.txt file
for the moment.

## Building

If you have everything installed, then building should be as simple as the
following:

```bash
source /opt/ros/humble/setup.bash
colcon build --merge-install
```

The first line should be replaced by the path to whatever ROS 2 Humble
(or later) installation you intend to use this node with.

## Running

There are two steps to running; setting up parameters correctly, and then
launching the node.  See the sections below for how to do this.

### Setting up the parameters

The following parameters will need to be set before starting the node.  Note
that while there is stub code to monitor changes to the parameters while the
node is running, that stub code doesn't actually do anything other than log
the fact that you want to make changes.  This may change in the future.

- "geofog_gps_utm_enu_topic" - This is a string that must be a valid topic for
   the node to listen to.  The expectation is that this topic is produced by
   the GeoFog.  The messages on the topic must be [`nav_msgs::msg::Odometry`]
   instances containing [UTM][1] messages in the east-north-up(ENU) coordinate
   system.  *This node cannot distinguish the coordinate system that is used
   from the [`nav_msgs::msg::Odometry`] instances directly!*  Make sure the
   topic you're listening contains the correct information! The default value
   for this parameter is "/gps/utm_enu".
- "odom_frame" - This is a string that contains the frame identifier for the
   Odom topic.  It is used to query the TF tree for the current estimate of
   the odometry via the `lookupTransform` method.  The default for this value
   is "odom"

There is a helper script in at 'scripts/set_parameter.sh' that may be useful
to look at; the only thing that it does is set the parameters to their
default values, but it does show how you can do it from the command line if
you need to.

### Launching the node

Look in the 'launch' directory for an example 'run.launch.py' file which will
explain how to launch this node.


[1]: https://en.wikipedia.org/wiki/Universal_Transverse_Mercator_coordinate_system
