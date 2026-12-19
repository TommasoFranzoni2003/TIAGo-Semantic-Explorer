/* SYMBOL LIBRARY DONE IN ASSIGNMENT 3

    ##############################################################################################################################
    # RE-USED IN TASK 1 - FINAL PROJECT
    # This functions They calculate exactly the same 3 properties defined in the ontology 'tiago_environment.owl' (TASK 1.1):
    #   - on(obj_A):- obj_B
    #   - leftOf(obj_A):- obj_B
    #   - rightOf(obj_A):- obj_B
    # 
    #   NOTE: these are the base relations on which create the predicates (Task 1.2)
    #
    ##############################################################################################################################

*/
#include "tiago_the_explorer/symbol_library.hpp"

// Spatial thresholds (in meters) used for predicate evaluation
#define THRESHOLD_X 1.5
#define THRESHOLD_Y 1.5
#define THRESHOLD_Z 0.05

std::vector<std::string> symbol_names = {"on", "leftOf", "rightOf"};

bool SymbolLibrary::on(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the on predicate
    // DONE!!!
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Defines the lower boundry of object 1 and the upper boundry of object 2
    double obj1_bottom_z = obj1.bbox.center.position.z - (obj1.bbox.size.z / 2); //lower= center - height/2
    double obj2_top_z = obj2.bbox.center.position.z + (obj2.bbox.size.z / 2); //upper= center + height/2

    
    /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    /* FINAL PROJECT - TASK 1.3: Special case for ground_plane (for using predicate positionedDirectlyOnFloor/1)
        Gazebo publishes ground_plane with NaN bbox values => causes NaN comparisons between the floor (obj2) and the other object (obj1)
        Since the floor (=obj2) lies at z=0 across the whole scene => check directly if obj1's bottom touches z=0 */
    if (obj2.name=="ground_plane") {
        return std::isfinite(obj1_bottom_z) && obj1.bbox.size.z>0.0 && std::abs(obj1_bottom_z)<=THRESHOLD_Z;
    }
    /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


    // Calculates the difference between the lower boundry of object 1 and upper boundry of object 2 => point of contact between the two objects
    double z_difference = obj1_bottom_z - obj2_top_z;

    // Calculates the difference between the centres of the two objects in the horizontal plane
    double x_center_difference = std::abs(obj1.bbox.center.position.x - obj2.bbox.center.position.x);
    double y_center_difference = std::abs(obj1.bbox.center.position.y - obj2.bbox.center.position.y);

    // Defining wheter object 1 is on top of object 2 or not
    // This assumes that object 1 is on top of object 2 if the centre point of object 1 is within the horizontal boundries of object 2
    // There is also a 0.05 m threshold for the z axis as the bounding boxes may not necessarily be 100% accurate
    return std::abs(z_difference) <= THRESHOLD_Z && x_center_difference <= obj2.bbox.size.x /2 && y_center_difference <= obj2.bbox.size.y / 2;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

bool SymbolLibrary::leftOf(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the leftOf predicate
    // leftOn(A,B): A is on the left of B
    // NB: ROS CONVENTION = right-hand rule => +x points outward, +y points on the left and +z points on the top
    // since this rule, we have the opposite of the logic statement => -(upper_A<=lower_B) <=> lower_A>=upper_B
    // see video: https://youtu.be/NNFkpnlwVtA?si=-WcvxmL-oSuvUoMJ (reference system)
    // algorithm
    // 1) check if lower_A >= upper_B (side => y coordinates)
    // 2) A and B must be enough close => check if |center_A - center_B|<=threshold (deep => x coordinates)
    // 3) the lower border of A and B must be on the same height => check if |lower_A - lower_B|<=threshold (height => z coordinates)
    // DONE!!!
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // ------------ Step 1) ------------
    // Define the lower limit of A (object 1) in y coordinates
    double obj1_lower_y= obj1.bbox.center.position.y - obj1.bbox.size.y/2;

    // Define the upper limit of B (object 2) in y coordinates
    double obj2_upper_y= obj2.bbox.center.position.y + obj2.bbox.size.y/2;

    // check the condition lower_A >= upper_B in y coordinates (and also a maximum safety limit)
    if(!(obj1_lower_y>=obj2_upper_y && std::abs(obj1_lower_y-obj2_upper_y) <= THRESHOLD_Y)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 1 satisfied => let's continue

    // ------------ Step 2) ------------
    //check the condition |center_A - center_B|<=threshold in x coordinates
    if(!(std::abs(obj1.bbox.center.position.x - obj2.bbox.center.position.x) <= THRESHOLD_X)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 2 satisfied => let's continue

    // ------------ Step 3) ------------
    // Define the lower limit of A (object 1) in z coordinates
    double obj1_lower_z= obj1.bbox.center.position.z - obj1.bbox.size.z/2;

    // Define the lower limit of B (object 2) in z coordinates
    double obj2_lower_z= obj2.bbox.center.position.z - obj2.bbox.size.z/2;
    
    //check the condition |lower_A - lower_B|<=threshold in z coordinates
    if(!(std::abs(obj1_lower_z - obj2_lower_z) <= THRESHOLD_Z)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 3 satisfied => all conditions satisfied => return true
    return true;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

bool SymbolLibrary::rightOf(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the rightOf predicate
    // rightOn(A,B): A is on the right of B
    // same approach of the predicate leftOf(A,B) => must invert only the step 1 => -(lower_A >= upper_B) <=> upper_A <= lower_B
    // algorithm
    // 1) check if lower_A <= upper_B (side => y coordinates)
    // 2) A and B must be enough close => check if |center_A - center_B|<=threshold (deep => x coordinates)
    // 3) the lower border of A and B must be on the same height => check if |lower_A - lower_B|<=threshold (height => z coordinates)
    // DONE!!!
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // ------------ Step 1) ------------
    // Define the upper limit of A (object 1) in y coordinates
    double obj1_upper_y= obj1.bbox.center.position.y + obj1.bbox.size.y/2;

    // Define the lower limit of B (object 2) in y coordinates
    double obj2_lower_y= obj2.bbox.center.position.y - obj2.bbox.size.y/2;

    // check the condition upper_A <= lower_B in y coordinates (and also a maximum safety limit)
    if(!(obj1_upper_y<=obj2_lower_y && std::abs(obj1_upper_y-obj2_lower_y) <= THRESHOLD_Y)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 1 satisfied => let's continue

    // ------------ Step 2) ------------
    //check the condition |center_A - center_B|<=threshold in x coordinates
    if(!(std::abs(obj1.bbox.center.position.x - obj2.bbox.center.position.x) <= THRESHOLD_X)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 2 satisfied => let's continue

    // ------------ Step 3) ------------
    // Define the lower limit of A (object 1) in z coordinates
    double obj1_lower_z= obj1.bbox.center.position.z - obj1.bbox.size.z/2;

    // Define the lower limit of B (object 2) in z coordinates
    double obj2_lower_z= obj2.bbox.center.position.z - obj2.bbox.size.z/2;
    
    //check the condition |lower_A - lower_B|<=threshold in z coordinates
    if(!(std::abs(obj1_lower_z - obj2_lower_z) <= THRESHOLD_Z)) // if condition is not satisfied => stop!
        return false;

    // HERE: condition 3 satisfied => all conditions satisfied => return true
    return true;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}
