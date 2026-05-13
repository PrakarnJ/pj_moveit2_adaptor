/**
 * Copyright 2026 Prakarn Jaroonsorn <prakarn.jrs@gmail.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <iostream>
#include <string>
#include "pugixml.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

int main() {
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("pj_moveit2_adaptor");
    std::string RESOURCE_DIR = package_share_directory + "/config/" + "aether_arm.srdf";

    // Load the XML file
    pugi::xml_document doc;
    pugi::xml_parse_result result = doc.load_file(RESOURCE_DIR.c_str());

    // Check if the file was loaded successfully
    if (result) {
        // Find the group_state element with the specified name and group attributes
        std::string targetGroupStateName = "move_to_home";
        std::string targetGroup = "aether_arm";

        pugi::xml_node robotNode = doc.child("robot");
        for (pugi::xml_node groupStateNode = robotNode.child("group_state"); groupStateNode; groupStateNode = groupStateNode.next_sibling("group_state")) {
            std::string groupName = groupStateNode.attribute("group").as_string();
            std::string stateName = groupStateNode.attribute("name").as_string();

            if (groupName == targetGroup && stateName == targetGroupStateName) {
                // Extract and print the joint values
                std::cout << "Group State: " << stateName << " for Group: " << groupName << std::endl;
                for (pugi::xml_node jointNode = groupStateNode.child("joint"); jointNode; jointNode = jointNode.next_sibling("joint")) {
                    std::string jointName = jointNode.attribute("name").as_string();
                    double jointValue = jointNode.attribute("value").as_double();

                    std::cout << "Joint Name: " << jointName << ", Value: " << jointValue << std::endl;
                }
                break; // Stop searching once we find the desired group state
            }
        }
    } else {
        std::cerr << "Failed to load XML file." << std::endl;
        return 1;
    }

    return 0;
}
