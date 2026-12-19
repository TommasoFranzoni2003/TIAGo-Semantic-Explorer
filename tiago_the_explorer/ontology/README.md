# T01 Ontology and Inference

This folder contains the environment ontology for Task 01.

## Done so far

- Created an ontology in Protégé with a multi-level hierarchy for physical objects, agents, movable objects, static objects, and furniture.
- Added classes for the objects in the Assignment 4 world, including tables, bookshelf, bowl, beer, soda, bin, and floor.
- Added individuals matching the Gazebo model names, including `cafe_table`, `table`, `bookshelf`, `bowl`, `beer`, `coke_can`, `first_2015_trash_can`, `ground_plane`, and `tiago`.

## Still to do for T01

1. Create Prolog rules that use the ontology's classes and relations. Include at least four predicates connected to the ontology relations.
2. Create a ROS 2 inference node that receives runtime facts from perception, navigation, or control, performs Prolog inference, and makes inferred knowledge available to the system (for example, through the existing KB interface).
3. Add the new files and dependencies to the package build and launch setup. Install this ontology folder from `CMakeLists.txt` so the runtime node can find the OWL file after building.
4. Test the inference using observed facts and document how to build and run it in the project README.

