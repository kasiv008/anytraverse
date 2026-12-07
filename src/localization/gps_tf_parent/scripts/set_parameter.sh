# Copyright 2024 US DEVCOM Army Research Laboratory
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

ros2 service call /gps_tf_parent/set_parameters rcl_interfaces/srv/SetParameters "{
  \"parameters\": [
    {
      \"name\": \"microstrain_mode\",
      \"value\": {
        \"type\": 1,
        \"bool_value\": false
      }
    },
    {
      \"name\": \"geofog_gps_utm_enu_topic\",
      \"value\": {
        \"type\": 4,
        \"string_value\": \"/gps/utm_enu\"
      }
    },
    {
      \"name\": \"odom_frame\",
      \"value\": {
        \"type\": 4,
        \"string_value\": \"odom\"
      }
    },
    {
      \"name\": \"map_frame\",
      \"value\": {
        \"type\": 4,
        \"string_value\": \"map\"
      }
    }
  ]
}
"
