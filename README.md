# 🤖 TIAGo Autonomous Semantic Explorer & Manipulation Pipeline

An end-to-end autonomous robotics system built with **ROS 2 Humble**, **Gazebo**, **BehaviorTree.CPP**, **SWI-Prolog**, **scikit-learn**, and **OpenCV**. The project equips a simulated PAL Robotics **TIAGo** mobile manipulator with semantic scene understanding, online machine learning for object search, visual confirmation, and autonomous arm-pointing manipulation.

---

## 🎯 Project Overview & Objectives

The objective of this project is to design and implement a complete decision-making pipeline for a mobile manipulator operating in two stages:

- **Phase 1 — Exploration & Knowledge Acquisition:** Supports two selectable modes via `exploring_mode` in `exploration_tree.xml`:
  - **Mode 1 (Default — Teleoperated Exploration):** The operator drives TIAGo via keyboard/joystick to map the room, build semantic knowledge, and train the online ML model.
  - **Mode 2 (Autonomous Frontier-Based Exploration):** TIAGo explores the environment autonomously via Nav2 using a nearest-frontier heuristic (`SelectFrontierGoalBehavior`), without requiring manual teleoperation.
- **Phase 2 — Fully Autonomous Search & Manipulation:** Once all ontology targets are discovered, TIAGo automatically transitions to fully autonomous patrolling, ML-guided object search, OpenCV visual confirmation, and arm pointing.

The system is built with an **incremental, three-layer architecture** orchestrated by a single unified **Behavior Tree** (`behaviour_trees/exploration_tree.xml`):

1. **Layer 1 — Semantic Knowledge Representation & Runtime Inference:** Maps the environment via SLAM, computes spatial relations (`on`, `leftOf`, `rightOf`), and uses an **OWL domain ontology** combined with embedded **SWI-Prolog** rules to deduce higher-level semantic knowledge stored in a **MongoDB Knowledge Base (KB)**.
2. **Layer 2 — Online Learning & ML-Guided Autonomous Search:** Trains an online `DecisionTreeClassifier` (`learning_node.py`) on semantic and geometric surface features to predict the most likely support surface for target objects (`coke_can`, `bowl`, `beer`) and autonomously patrol/search for them via **Nav2**, adapting at runtime if objects are relocated.
3. **Layer 3 — OpenCV Visual Confirmation & Arm Pointing:** Verifies each target object through TIAGo's RGB head camera (`camera_perception_node.py`) using calibrated HSV masks, shape/context checks, and arm-motion gating, then executes a 5-waypoint **`FollowJointTrajectory`** motion (`PointAtObjectBehavior`) to point directly at the object and safely return to rest.

### 🛠️ Tech Stack

- **Robotics & Middleware:** ROS 2 Humble, Nav2, SLAM Toolbox, Gazebo, `cv_bridge`, `FollowJointTrajectory`
- **Decision Making & Reasoning:** BehaviorTree.CPP v4 (`behaviortree_ros2`), SWI-Prolog (C/C++ embedded), TinyXML-2, OWL Ontology
- **Perception & Machine Learning:** OpenCV (Python), `scikit-learn` (`DecisionTreeClassifier`, `DictVectorizer`, `LeaveOneOut`), MongoDB

---

## 🎥 System Demonstration

Watch the full autonomous pipeline in action (exploration, semantic inference, ML-guided patrolling, OpenCV visual confirmation, and arm pointing):

[![Watch Full Demo Video](https://img.youtube.com/vi/ZJ1RVXo3EsU/maxresdefault.jpg)](https://youtu.be/ZJ1RVXo3EsU)

---

## 🧠 1. Semantic Knowledge Representation & Runtime Inference

The foundation of the pipeline is a semantic perception and reasoning layer structured around three components:

- **Domain Ontology (`ontology/tiago_environment.owl`):** Defines the environment's class hierarchy (e.g., `Object`, `MovableObject`, `SupportSurface`, `Floor`, `Container`, `Beverage`, `Soda`, `ExplorationTarget`), object property axioms (such as the inverse relation between `leftOf` and `rightOf`), and `NamedIndividual` assertions matching the Gazebo world models (`bowl`, `coke_can`, `beer`, `cafe_table`, `table`, `bookshelf`, `first_2015_trash_can`, `ground_plane`).
- **Prolog Reasoning Rules (`prolog/inference_rules.pl`):** Combines static ontological axioms with runtime spatial observations (`on/2`, `leftOf/2`, `rightOf/2`) to perform transitive class reasoning (`subclass_trans/2`, `is_a/2`), inverse-property resolution (`are_inverse/2`), and runtime inference of higher-level semantic predicates.
- **Behavior Tree Integration (`PerceptionAndKB` SubTree):** Computes base spatial predicates, updates MongoDB, runs `InferKnowledgeBehaviour` via embedded SWI-Prolog, writes all newly deduced fluents to the KB, and stores reachable proxy TF poses. Exploration terminates automatically via `CheckExplorationDoneBehaviour` once every `ExplorationTarget` defined in `tiago_environment.owl` is recorded in the KB.
  - *Floor perception handling:* `CheckObjectNearbyBehaviour` explicitly appends `ground_plane` whenever at least one other nearby object is detected, while `SymbolLibrary::on` handles Gazebo's `NaN`/`inf` bounding box for `ground_plane` by checking contact directly against `z = 0`.

### Ontology Visualization

![TIAGo environment ontology](tiago_the_explorer/ontology/ontology.png)

### Predicates Overview

**Base Spatial Predicates** *(computed at runtime by `SymbolLibrary`)*

| Predicate | Description |
| :--- | :--- |
| `on(Obj1, Obj2)` | Holds when `Obj1` rests vertically on top of `Obj2` within horizontal and `z`-axis tolerances (with dedicated `z = 0` handling for `ground_plane`). |
| `leftOf(Obj1, Obj2)` | Holds when `Obj1` is positioned to the left of `Obj2` (`+y` direction in ROS coordinates) at a comparable depth and height. |
| `rightOf(Obj1, Obj2)` | Holds when `Obj1` is positioned to the right of `Obj2` (`-y` direction in ROS coordinates) at a comparable depth and height. |

**Ontological & Reasoning Helpers** *(internal Prolog rules)*

| Predicate | Description |
| :--- | :--- |
| `subclass_trans(Sub, Super)` | Computes transitive `SubClassOf` inheritance across the ontology hierarchy. |
| `is_a(Individual, Class)` | Checks direct or inherited class membership for an individual. |
| `are_inverse(P1, P2)` | Symmetric lookup for `InverseObjectProperties` axioms (e.g., `leftOf` ↔ `rightOf`). |

**Inferred Higher-Level Predicates** *(deduced by SWI-Prolog and stored in MongoDB)*

| Category | Predicate | Inference Condition |
| :--- | :--- | :--- |
| **Utility** | `inferredLeftOf(Obj1, Obj2)` | `Obj1` and `Obj2` are instances of `Object`, and either `leftOf(Obj1, Obj2)` holds directly or `rightOf(Obj2, Obj1)` holds via inverse properties. |
| **Utility** | `inferredRightOf(Obj1, Obj2)` | `Obj1` and `Obj2` are instances of `Object`, and either `rightOf(Obj1, Obj2)` holds directly or `leftOf(Obj2, Obj1)` holds via inverse properties. |
| **Utility** | `supportedBy(Obj, Surface)` | `Obj` is a `MovableObject`, `Surface` is a `SupportSurface`, and `on(Obj, Surface)` holds. |
| **Domain** | `positionedDirectlyOnFloor(Obj)` | `Obj` is an `Object`, `Surface` is a `Floor` (`ground_plane`), and `on(Obj, Surface)` holds. |
| **Domain** | `nextToOnSupport(Obj1, Obj2, Surface)` | Two distinct objects (`Obj1 \= Obj2`) are both `supportedBy` the same `Surface` and satisfy `inferredLeftOf(Obj1, Obj2)` or `inferredRightOf(Obj1, Obj2)`. |
| **Domain** | `beverageOnSupport(Obj, Surface)` | `Obj` is `supportedBy` `Surface` and is an instance of `Beverage`. |
| **Domain** | `containerOnSupport(Obj, Surface)` | `Obj` is `supportedBy` `Surface` and is an instance of `Container` (directly or via subclass inheritance, e.g., `Soda` → `Beverage` → `Container`). |

---

## 📊 2. Online Learning & ML-Guided Target Search

Building on top of the semantic KB, the second layer introduces an online Machine Learning loop that learns where object classes are typically placed and guides Nav2 autonomous search:

1. **Phase 1 — Exploration & Online Training (Teleoperated or Frontier-Based):**
   - Controlled by `exploring_mode` in `exploration_tree.xml`: in **Mode 1 (default)** the operator manually drives TIAGo around the room via `teleop_twist_keyboard`; in **Mode 2**, `SelectFrontierGoalBehavior` autonomously selects the nearest safe unexplored frontier on `/map` and sends goals to Nav2 on `/goal_pose` (with timeout and anti-stall blacklisting).
   - At each cycle, `PerceptionAndKB` updates the KB and stores reachable **proxy TF poses** (`StoreObjectPosesBehaviour` prefers a robot pose at roughly **1.0 m** from each piece of furniture so Nav2 can approach it cleanly without colliding with the obstacle costmap).
   - `PublishTrainingSampleBehaviour` extracts semantic and geometric features for each encountered support surface (`target_class`, `surface_class`, `surface_area_m2`, `surface_height_m`, `other_object_count`, `other_beverage_count`, and binary label `found_target`) and publishes CSV rows on `/placement_training_sample`.
   - `scripts/learning_node.py` appends unique rows to `~/.ros/tiago_the_explorer/placement_training_data.csv` (initialized from the packaged starter dataset `config/placement_training_data.csv`) and retrains a `scikit-learn` pipeline (`DictVectorizer` + `DecisionTreeClassifier(max_depth=4, class_weight="balanced", random_state=42)`).
   - Phase 1 ends automatically when `CheckExplorationDoneBehaviour` confirms all `ExplorationTarget` objects are in the KB, transitioning TIAGo into fully autonomous Phase 2.

2. **Phase 2 — ML-Guided Patrolling Search (`coke_can` → `bowl` → `beer` → repeat):**
   - Wrapped in `<Repeat num_cycles="-1">`, TIAGo continuously searches for `coke_can`, `bowl`, and `beer` using the reusable `SearchTarget` subtree:
     1. **`PredictSurfaceBehavior`:** Calls `/predict_placement_surface` with all candidate surfaces and `checked_surfaces`. The learning node scores unchecked candidates and returns the highest-probability surface.
     2. **`PublishSurfaceToReachBehavior`:** Looks up the surface's proxy TF pose in `map` and publishes it to `/goal_pose` for Nav2. If TIAGo is already within **0.6 m** of the goal (e.g., transitioning between two objects on the same table), it publishes its current pose to prevent unnecessary local maneuvers.
     3. **`CheckTargetReachedBehavior`:** Waits until TIAGo reaches the goal within the arrival tolerance (`0.75 m`).
     4. **`PerceptionAndKB` + `PublishTrainingSampleBehaviour`:** Refreshes the perceived scene at the reached surface and publishes newly observed configurations to the learning node, enabling online adaptation if objects are moved in Gazebo.
     5. **`CheckTargetOnSurfaceBehavior`:** Verifies `on(target_object, predicted_surface)`. On `SUCCESS`, the tree proceeds to visual confirmation and pointing; on `FAILURE`, the surface is appended to `checked_surfaces` and `RetryUntilSuccessful` queries the next most probable surface.

### Decision Tree Visualization

This diagram shows the tree fitted to the 12 examples in the packaged starter CSV using the model settings configured in `learning_node.py`. The exact splits adapt as the node retrains with new samples collected during operation.

![Example decision tree for surface prediction](tiago_the_explorer/scripts/decision_tree.png)

### Model Evaluation (`evaluate_model.py`)

A standalone evaluation script computes **Leave-One-Out Cross-Validation (LOOCV)** metrics (`Accuracy`, `Precision`, `Recall`, `F1-Score`, `Confusion Matrix`) and Gini Feature Importance plots from the collected dataset:

```bash
cd ~/tiago_ws
python3 src/TIAGo-Semantic-Explorer/tiago_the_explorer/scripts/evaluate_model.py
```

<p align="center">
  <img src="tiago_the_explorer/images/evaluation_example.png" alt="Example LOOCV confusion matrix and Gini feature importance" width="700" />
</p>

*(Example output on `n = 20` collected samples: LOOCV Confusion Matrix on the left achieving `Accuracy = 0.85`, `Precision = 0.71`, `Recall = 0.83`, and `F1 = 0.77`, alongside full-model Gini Feature Importance on the right, highlighting `surface_area_m2` and `other_object_count` as the most influential features.)*

---

## 👁️ 3. Visual Perception & Arm Pointing Manipulation

Once `CheckTargetOnSurfaceBehavior` confirms `on(target_object, predicted_surface)` in the KB, the third layer performs camera-based visual verification and physical pointing before moving to the next target:

1. **OpenCV Camera Perception Node (`scripts/camera_perception_node.py`):**
   - Subscribes to TIAGo's RGB camera (`/head_front_camera/rgb/image_raw`) via `cv_bridge` and to `/joint_states` to monitor the arm position (`arm_2_joint`).
   - Processes incoming frames in a background thread, converting BGR images to **HSV** color space and applying binary masks with morphological filtering (`MORPH_OPEN` and `MORPH_CLOSE`) to isolate `coke_can`, `beer`, and `bowl`.
   - To prevent TIAGo's white arm from triggering false `bowl` detections, `bowl` candidates are additionally filtered by contour area, frame-edge/bottom exclusion, **convex-hull solidity**, **aspect ratio**, a **wooden-table context ring**, and **arm-motion gating** (`arm_at_rest`).
   - Maintains a **1-second persistence buffer** (`last_seen`) to bridge brief visual occlusions, publishes detected target names on `/perception/detected_objects`, streams annotated frames on `camera_sensor_analyzed`, and provides a live OpenCV window (`image`) supporting left-click HSV inspection.

2. **Visual Confirmation (`CheckObjectSeenInCamera`):**
   - Subscribes to `/perception/detected_objects` and waits until `{target_object}` is visually confirmed by the camera node, allowing Nav2 to complete its final alignment toward the table.

3. **Arm Pointing Manipulation (`PointAtObjectBehavior`):**
   - Triggered only after visual confirmation succeeds. Uses the target's pose from `{latest_objects}` to send a 5-waypoint `FollowJointTrajectory` action goal commanding TIAGo's arm to lift safely, point toward the detected object, hold the pose, retract, and return to rest.

### 🦾 Arm Pointing Trajectory (5-Waypoint Sequence)

![TIAGo 5-waypoint arm pointing trajectory](tiago_the_explorer/images/pointing_trajectory.png)

*(5-waypoint `FollowJointTrajectory` sequence executed by `PointAtObjectBehavior`: **1. Lift** at `t = 2 s` via `arm_2_joint`, **2. Point** at `t = 5 s` via `arm_1_joint` toward the target, **3. Hold** until `t = 8 s`, **4. Retract** at `t = 11 s`, and **5. Tuck** back to rest at `t = 14 s`.)*

### 📷 OpenCV Perception Pipeline (`camera_perception_node.py`)

```mermaid
flowchart TD
    A["1. Camera Frame Acquisition<br/>(/head_front_camera/rgb/image_raw)"]
    --> B["2. Frame Queue & Parallel Thread<br/>(non-blocking background processing)"]
    --> C["3. BGR Conversion<br/>(ROS image → OpenCV via cv_bridge)"]
    --> D["4. HSV Conversion & Binary Masks<br/>(coke_can, beer, bowl color isolation)"]
    --> E["5. Noise Filtering & Detection<br/>(morphological filters + shape/context checks)"]
    --> F["6. Publish Results<br/>(/perception/detected_objects &amp; camera_sensor_analyzed)"]
```

![OpenCV camera feed and binary HSV mask example](tiago_the_explorer/images/perception.png)

*(Example: raw camera frame on the left and the resulting binary HSV `bowl_mask` on the right, isolating the white bowl on the wooden table.)*

#### Calibrated HSV Thresholds

| Target Object | Hue (`H`) | Saturation (`S`) | Value (`V`) | Additional Filtering |
| :--- | :--- | :--- | :--- | :--- |
| **`coke_can`** | `[0, 1]` ∪ `[170, 180]` | `[45, 255]` | `[30, 120]` / `[30, 255]` | Contour area filtering to exclude background surfaces |
| **`beer`** | `[100, 135]` | `[120, 255]` | `[25, 255]` | Bounding box extended upward to cover the full bottle |
| **`bowl`** | `[0, 180]` | `[0, 45]` | `[200, 255]` | Shape solidity & aspect ratio, arm-motion gating, and wooden-table context (`H=[12,28]`, `S=[50,255]`, `V=[40,255]`) |

---

## 🌳 Behavior Tree Architecture

The entire mission is orchestrated by `behaviour_trees/exploration_tree.xml`, structured into three modular subtrees:

### 1. Main Execution Loop (`Exploration`)

```mermaid
flowchart TD
    Init["Script:<br/>exploring_mode := 1 (Teleop) / 2 (Frontier)<br/>nearby_r1 := 1.35 | nearby_r2 := 2.15 | arrive_tol := 0.75"] --> RootSeq["Sequence (→)"]
    RootSeq --> P1Retry["Phase 1: Exploration &amp; Online Learning<br/>RetryUntilSuccessful (∞)"]
    RootSeq --> P2Rep["Phase 2: Autonomous Patrolling &amp; Pointing<br/>Repeat (∞)"]

    P1Retry --> P1Seq["Sequence (→)"]
    P1Seq --> P1FS["ForceSuccess"] --> P1Inner["Sequence (→)"]
    P1Inner --> P1Mode["0) If exploring_mode == 2 →<br/>SelectFrontierGoalBehavior (/goal_pose)"]
    P1Inner --> P1Sub[["1) SubTree: PerceptionAndKB<br/>(nearby_radius = 1.35 m)"]]
    P1Inner --> P1Pub["2) ForceSuccess →<br/>PublishTrainingSampleBehaviour"]
    P1Seq --> P1Done["3) CheckExplorationDoneBehaviour"]

    P2Rep --> P2Seq["Sequence (→)"]
    P2Seq --> S1["Target 1: 'coke_can'<br/>→ SearchTarget (Steps 4–12)"]
    P2Seq --> S2["Target 2: 'bowl'<br/>→ SearchTarget (Steps 4–12)"]
    P2Seq --> S3["Target 3: 'beer'<br/>→ SearchTarget (Steps 4–12)"]
```

### 2. `PerceptionAndKB` SubTree

```mermaid
flowchart TD
    SubRoot["Sequence (→)"] --> R1["1. RetryUntilSuccessful →<br/>ModelStatesSubBehaviour"]
    SubRoot --> R2["2. RetryUntilSuccessful →<br/>BoundingBoxSubBehaviour"]
    SubRoot --> IfNear{"3. IfThenElse (?)"}

    IfNear --> Near(["CheckObjectNearbyBehaviour<br/>(d &lt; {nearby_radius})"])
    IfNear -->|THEN| SeqKB["Sequence (→)"]

    SeqKB --> Calc["CalculateSymbolValuesBehaviour<br/>(on, leftOf, rightOf)"]
    SeqKB --> UpdBase["UpdateKBBehaviour<br/>(base fluents)"]
    SeqKB --> FSInf["ForceSuccess →<br/>InferKnowledgeBehaviour + UpdateKBBehaviour"]
    SeqKB --> Store["StoreObjectPosesBehaviour<br/>(proxy pose ~1.0 m)"]
```

### 3. `SearchTarget` SubTree (ML Search, Camera Verification & Pointing)

```mermaid
%%{init: {'flowchart': {'nodeSpacing': 18, 'rankSpacing': 35}}}%%
flowchart TD
    SRst["Script:<br/>checked_surfaces := ''"] --> SRetry["RetryUntilSuccessful<br/>(10 attempts)"]
    SRetry --> SSeq["Sequence (→)"]

    SSeq --> Pred["4–5) PredictSurface<br/>Behavior<br/>(/predict_placement_surface)"]
    SSeq --> PubGoal["6) PublishSurface<br/>ToReachBehavior<br/>(/goal_pose)"]
    SSeq --> Reach["7) RetryUntilSuccessful (∞)<br/>→ CheckTargetReached<br/>(tol = 0.75 m)"]
    SSeq --> RefKB["8) ForceSuccess →<br/>PerceptionAndKB<br/>(r = 2.15 m)"]
    SSeq --> RefML["9) ForceSuccess →<br/>PublishTraining<br/>SampleBehaviour"]
    SSeq --> Verify["10) CheckTarget<br/>OnSurfaceBehavior"]
    SSeq --> CamFS["ForceSuccess"] --> CamSeq["Sequence (→)"]
    CamSeq --> Cam["11) CheckObject<br/>SeenInCamera"]
    CamSeq --> Point["12) PointAtObject<br/>Behavior"]
```

---

## ⚙️ Build & Installation

### 1. System Prerequisites

This project runs on **Ubuntu 22.04** (native or WSL2 on x86_64) with **ROS 2 Humble** (`ros-humble-desktop`) and **MongoDB** (`mongodb-org`).

Install the required ROS 2 simulation, navigation, manipulation, Prolog, ML, and OpenCV packages:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-tiago-gazebo ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-moveit ros-humble-teleop-twist-keyboard ros-humble-tf-transformations \
  ros-humble-vision-msgs ros-humble-cv-bridge 'ros-humble-behaviortree-cpp*' \
  swi-prolog python3-sklearn python3-matplotlib python3-numpy python3-opencv \
  python3-pymongo python3-termcolor python3-colcon-common-extensions
```

Ensure MongoDB is installed and running (`sudo systemctl enable --now mongod`).

### 2. Workspace Setup & External Dependencies

> **Attribution Notice:** Our project implementation lives inside `tiago_the_explorer/`. To allow compiling and running the full simulation out of the box, this repository also includes the course-provided support package inside `third_party/ssy236-dependencies/`, while standard public dependencies must be cloned into the same ROS 2 workspace:
> - **`third_party/ssy236-dependencies/`** *(included, course-provided)* — ROS 2 Knowledge Base interface (`kb_interface`) and custom messages provided by the *SSY236 — Decision-Making for Autonomous Systems* course (Chalmers University of Technology), based on Prof. Alex Mitrevski's robotics tools ([`robot-swiss-army-knife`](https://github.com/alex-mitrevski/robot-swiss-army-knife)).
> - **`BehaviorTree.ROS2`** *(external, public)* — Official BehaviorTree.CPP ROS 2 integration.
> - **`gazebo_models`** *(external, public)* — Standard OSRF Gazebo 3D model database required to load the simulation world.

Create a ROS 2 workspace and clone this repository alongside the public dependencies:

```bash
mkdir -p ~/tiago_ws/src
cd ~/tiago_ws/src

# 1. Clone this repository (includes tiago_the_explorer + third_party/ssy236-dependencies)
git clone [https://github.com/TommasoFranzoni2003/TIAGo-Semantic-Explorer.git](https://github.com/TommasoFranzoni2003/TIAGo-Semantic-Explorer.git)

# 2. Clone required public external dependencies
git clone [https://github.com/BehaviorTree/BehaviorTree.ROS2.git](https://github.com/BehaviorTree/BehaviorTree.ROS2.git)
git clone [https://github.com/osrf/gazebo_models.git](https://github.com/osrf/gazebo_models.git)
touch gazebo_models/COLCON_IGNORE
```

Export `GAZEBO_MODEL_PATH` so Gazebo can locate the world models (add this line to `~/.bashrc` to make it permanent):

```bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/tiago_ws/src/gazebo_models
```

### 3. Build the Workspace

```bash
source /opt/ros/humble/setup.bash
cd ~/tiago_ws
colcon build
source ~/tiago_ws/install/setup.bash
```

*(To rebuild only the main package after code or XML changes, run `colcon build --packages-select tiago_the_explorer` and re-source `install/setup.bash`.)*

---

## 🚀 Running the System

### Selecting the Exploration Mode (Phase 1)

Open `tiago_the_explorer/behaviour_trees/exploration_tree.xml` and set `exploring_mode` in the initial `<Script>` node:

```xml
<!-- 1 = Manual (Teleop) | 2 = Autonomous (Frontier-based via Nav2) -->
<Script code="exploring_mode := 1; nearby_r1 := 1.35; nearby_r2 := 2.15; arrive_tol := 0.75"/>
```

After changing `exploring_mode` (or any XML/C++ file), rebuild the package and re-source the workspace before launching:

```bash
cd ~/tiago_ws
colcon build --packages-select tiago_the_explorer
source ~/tiago_ws/install/setup.bash
```

### Prerequisites Before Launch

1. Verify MongoDB is active:
   ```bash
   sudo systemctl status mongod
   ```
   *(If inactive, start it with `sudo systemctl start mongod`.)*
2. Clear the Knowledge Base before starting a new run:
   ```bash
   python3 ~/tiago_ws/src/TIAGo-Semantic-Explorer/third_party/ssy236-dependencies/kb_interface/test/clear_kb.py
   ```
3. Ensure an active graphical session (`DISPLAY` set) for Gazebo and the live OpenCV perception window.

### Launch Sequence

Source the workspace (`source ~/tiago_ws/install/setup.bash`) in **every** terminal before running the commands below.

1. **Terminal 1 — Gazebo Simulation, Nav2, and SLAM:**
   ```bash
   ros2 launch tiago_the_explorer tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True
   ```
2. **Terminal 2 — Knowledge Base Interface (MongoDB):**
   ```bash
   ros2 launch kb_interface kb_interface.launch.py
   ```
3. **Terminal 3 — Real-Time KB Debugger (Optional):**
   ```bash
   python3 ~/tiago_ws/src/TIAGo-Semantic-Explorer/third_party/ssy236-dependencies/kb_interface/test/kb_state_debugger.py
   ```
4. **Terminal 4 — Behavior Tree Executor:**
   ```bash
   ros2 launch tiago_the_explorer tree_executor.launch.xml
   ```
5. **Terminal 5 — Keyboard Teleoperation *(only required for `exploring_mode := 1`; skip if using `exploring_mode := 2`)*:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped
   ```
6. **Terminal 6 — Online Learning Node (launch BEFORE triggering the BT):**
   ```bash
   ros2 run tiago_the_explorer learning_node.py
   ```
7. **Terminal 7 — OpenCV Camera Perception Node (launch BEFORE triggering the BT):**
   ```bash
   ros2 run tiago_the_explorer camera_perception_node.py
   ```
8. **Terminal 8 — Trigger the Behavior Tree Execution:**
   ```bash
   ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: Exploration}"
   ```

---

## 📚 References & Technical Documentation

Key libraries, frameworks, and technical resources referenced during development:

- **Knowledge Representation & Prolog Reasoning:**
  - [SWI-Prolog C/C++ Embedding Interface](https://www.swi-prolog.org/pldoc/man?section=embedded) (`PlFunctor`, [C API](https://www.swi-prolog.org/pldoc/man?section=calling-prolog-from-c), [Signal Handling](https://www.swi-prolog.org/pldoc/man?section=sigembedded)) — embedded inside `InferKnowledgeBehaviour` for runtime assertion and querying of spatial fluents.
  - [TinyXML-2](https://leethomason.github.io/tinyxml2/) — used to parse `tiago_environment.owl` at startup and extract ontological axioms (`<SubClassOf>`, `<ClassAssertion>`, `<InverseObjectProperties>`).
  - [WebKat-MealRobot](https://food-ninja.github.io/WebKat-MealRobot/) — reference for composing elementary spatial relations into higher-level semantic predicates in Prolog.
- **Behavior Trees & ROS 2 Architecture:**
  - [BehaviorTree.CPP Documentation](https://behaviortree.dev/docs/category/tutorials-basic) ([Ports & Bidirectional Ports](https://www.behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports/), [Subtrees](https://www.behaviortree.dev/docs/tutorial-basics/tutorial_05_subtrees)) — extended to `behaviortree_ros2` plugins with custom ROS message ports, reusable subtrees (`PerceptionAndKB`, `SearchTarget`), and control decorators.
  - [ROS 2 Humble Tutorials](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html) ([C++ Services](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html), [Python Pub/Sub](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)) — asynchronous service clients inside BT nodes and Python perception/learning nodes.
- **Online Machine Learning & Evaluation:**
  - [scikit-learn Documentation](https://scikit-learn.org/stable/modules/generated/sklearn.tree.DecisionTreeClassifier.html) (`DecisionTreeClassifier`, [`DictVectorizer`](https://scikit-learn.org/stable/modules/generated/sklearn.feature_extraction.DictVectorizer.html), [`LeaveOneOut`](https://scikit-learn.org/stable/modules/generated/sklearn.model_selection.LeaveOneOut.html)) — online surface placement prediction (`learning_node.py`) and standalone LOOCV evaluation (`evaluate_model.py`).
- **Visual Perception & Arm Manipulation:**
  - [ROS 2 OpenCV Vision Pipeline (Hiwonder JetArm)](https://wiki.hiwonder.com/projects/JetArm/en/jetarm-orin-nano/docs/13.ROS2_OpenCV_Vision_Course.html) — adapted in `camera_perception_node.py` with calibrated HSV masks, morphological filtering, shape/wooden-table context checks, arm-motion gating, and a 1-second detection persistence buffer.
  - [MoveIt `FollowJointTrajectory`](https://moveit.picknik.ai/main/api/html/follow__joint__trajectory__controller__handle_8cpp_source.html) ([`FollowJointTrajectory.action`](https://docs.ros.org/en/noetic/api/control_msgs/html/action/FollowJointTrajectory.html), [`JointTrajectoryPoint.msg`](https://docs.ros.org/en/noetic/api/trajectory_msgs/html/msg/JointTrajectoryPoint.html)) & [TIAGo Steel Guide](https://cyberbotics.com/doc/guide/tiago-steel?version=R2023a) — used to implement the 5-waypoint arm-pointing trajectory in `PointAtObjectBehavior`.

---

## 🔮 Future Work

- **Reward-Driven Autonomous Exploration:** The current autonomous exploration mode (`exploring_mode := 2`) relies on a geometric nearest-frontier heuristic (`SelectFrontierGoalBehavior`) with no intrinsic exploration incentive or semantic reward signal. Integrating reinforcement learning approaches (such as **Q-learning** or information-gain-based Next-Best-View policies) to actively guide the robot toward high-value semantic regions is a natural next step.
- **RGB-D & Deep Learning Perception:** Replacing calibrated HSV color segmentation with a lightweight 3D object detector (e.g., YOLO + depth projection) to improve robustness under varying lighting and cluttered scenes.
- **Full Pick-and-Place Manipulation:** Extending `PointAtObjectBehavior` with MoveIt grasp planning to physically pick up and relocate confirmed target objects.

---

## 🎓 Credits & Academic Context

Final project for the course **SSY236 — Decision-Making for Autonomous Systems**, **Chalmers University of Technology**.

### Authors

- **Tommaso Franzoni** — *Politecnico di Torino*
- **Leon de Maddalena** — *ETH Zurich*
- **Emil Jägstedt** — *Chalmers University of Technology*
