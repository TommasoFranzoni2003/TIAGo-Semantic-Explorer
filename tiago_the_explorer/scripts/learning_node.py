#!/usr/bin/env python3
"""Run the online learner that scores candidate support surfaces for a target.

File flow:
1. Copy the packaged starter CSV to a writable ROS data folder and load its rows.
2. Make a train/test split, print a confusion matrix, then fit the live decision tree.
3. Listen for placement rows from TIAGO, validate and save each new row, then retrain.
4. Serve /predict_placement_surface by scoring unchecked candidates and returning
    the surface with the highest probability of containing the requested target.

Object and surface IDs are kept for reference, but the model learns from their
classes and the numeric scene context so it can generalize to other instances.

AI-use note:
AI assistance was used to help draft and explain this node.
"""

import csv
import math
import os
import shutil
from pathlib import Path
from typing import Any

# ROS 2 Python APIs provide the topic subscription and prediction service
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String

# This service is generated from srv/PredictPlacementSurface.srv in this package.
from tiago_the_explorer.srv import PredictPlacementSurface

from sklearn.feature_extraction import DictVectorizer
from sklearn.metrics import (
    accuracy_score,
    confusion_matrix,
    f1_score,
    precision_score,
    recall_score,
)
from sklearn.model_selection import train_test_split
from sklearn.pipeline import Pipeline
from sklearn.tree import DecisionTreeClassifier


# Every CSV row and every ROS sample must use this exact order and spelling
CSV_FIELDS = (
    "target_class",
    "target_object",
    "surface_id",
    "surface_class",
    "surface_area_m2",
    "surface_height_m",
    "other_object_count",
    "other_beverage_count",
    "found_target",
)

# These are the model's input features, the exact object and surface IDs are metadata.
# found_target is the training label, not an input feature.
# The tree learns to predict found_target from the target/surface classes and scene context.
FEATURE_FIELDS = (
    "target_class",
    "surface_class",
    "surface_area_m2",
    "surface_height_m",
    "other_object_count",
    "other_beverage_count",
)

# The label is binary: zero means not on this surface, and one means it is on this surface.
LABEL_FIELD = "found_target"


class PlacementLearningNode(Node):
    """Learn from TIAGO's examples (in the starter CSV and later learnings) and suggest the best unchecked surface."""

    def __init__(self) -> None:
        # Give the ROS node a stable name so it is easy to see in ros2 node list
        super().__init__("learning_node")

        # Here we declare a ROS parameter for the dataset path, allowing it to be overridden at runtime.
        # we dont need to override it for now, it will use the default dataset path
        self.declare_parameter("dataset_path", "")
        self.dataset_path = self._get_dataset_path()

        # Load the starter rows before accepting live samples. (starter dataset basically includes solutions)
        self.training_rows = self._load_dataset()
        self.seen_rows = {self._row_key(row) for row in self.training_rows}
        self.model: Pipeline | None = None

        # Evaluate the starter data, then fit the live model using all available rows.
        # if there is enough data, this will evaluate the starter data and train the live model
        # when another sample arrives later, it will be added to the training set and the model will be retrained.
        self._train_model(report_evaluation=True)

        # New rows arrive as comma-separated strings from PublishTrainingSampleBehaviour.
        # this is the subscription for receiving new training samples
        self.sample_subscription = self.create_subscription(
            String,                         # = type messages sent on the channel
            "/placement_training_sample",   # = name of the topic
            self._on_training_sample,       # = callback function
            10,                             # = queue slots
        )

        # @TOMMASO: you can send candidate surfaces here and receive the best unchecked one.
        # Create the service, which is accessible on the channel '/predict_placement_surface'
        self.prediction_service = self.create_service(
            PredictPlacementSurface,        # = srv format used for receive/reply
            "/predict_placement_surface",   # = channel used for the comunication client-server
            self._on_predict_surface,       # = callback function to invoke when arrived a new request => after discard the surfaces already checked,estimate the probability of finding the target on each of the remaining surfaces => return the surface with the max one
        )

        # Make the startup state and service contract visible in the ROS log.
        self.get_logger().info(f"Loaded {len(self.training_rows)} training rows from {self.dataset_path}")
        self.get_logger().info("Listening on /placement_training_sample")
        self.get_logger().info("Serving surface predictions on /predict_placement_surface")

    def _get_dataset_path(self) -> Path:
        """Choose and prepare the CSV file that this node will read and update.

        1. Use the optional dataset_path parameter if someone provided one.
        2. Otherwise, use a writable CSV under the user's ROS data folder.
        3. Create the parent folder if it does not exist yet.
        4. If the chosen CSV is missing, copy the packaged starter CSV there.
        5. Return the writable path so startup loading and new samples use the same file.
        """
        # The packaged CSV is the starter data that ships with this ROS package.
        # packaged in this case means the starter CSV that comes with the ROS package.
        package_share = Path(get_package_share_directory("tiago_the_explorer"))
        starter_path = package_share / "config" / "placement_training_data.csv"

        # Respect an explicitly configured path when a teammate provides another dataset.
        # this scenario is rather unlikely, but good practice to handle it
        configured_path = str(self.get_parameter("dataset_path").value).strip()
        if configured_path:
            writable_path = Path(configured_path).expanduser()
        else:
            # Keep live samples in the user's ROS data folder, not in an installed package directory.
            ros_home = Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros"))).expanduser()
            writable_path = ros_home / "tiago_the_explorer" / "placement_training_data.csv"

        # Create the parent folder before copying or appending any rows.
        # also this is just needed the first time we create the dataset file
        # after that the folder will already exist and this step is effectively a no-op.
        writable_path.parent.mkdir(parents=True, exist_ok=True)

        # On the first run, start with the dataset packaged alongside the ontology and BT config.
        if not writable_path.exists():
            if not starter_path.is_file():
                raise FileNotFoundError(f"Starter dataset is missing: {starter_path}")
            shutil.copyfile(starter_path, writable_path)

        return writable_path


    @staticmethod
    def _normalise_row(raw_row: dict[str, Any]) -> dict[str, str]:
        """Validate one sample row and make its values consistent before training.
        Basically, this function ensures that each row of csv is clean and readable

        1. Check that the target and surface names are present, then trim extra spaces.
        2. Convert area and height to numbers and reject invalid measurements.
        3. Convert the two context counts to non-negative whole numbers.
        4. Check that found_target is either 0 or 1.
        5. Return the cleaned row as strings so it can be written back to the CSV.
        """
        # Reject rows with missing or blank names before converting their measurements.
        text_fields = ("target_class", "target_object", "surface_id", "surface_class")
        row: dict[str, str] = {}
        for field in text_fields:
            value = str(raw_row.get(field, "")).strip()
            if not value:
                raise ValueError(f"Required field '{field}' is empty")
            row[field] = value

        # Bounding-box measurements must be finite numbers; negative sizes are not meaningful.
        for field in ("surface_area_m2", "surface_height_m"):
            number = float(raw_row[field])
            if not math.isfinite(number) or (field == "surface_area_m2" and number < 0.0):
                raise ValueError(f"Field '{field}' has an invalid value")
            row[field] = f"{number:.6f}"

        # Counts must be whole non-negative numbers.
        for field in ("other_object_count", "other_beverage_count"):
            number = int(raw_row[field])
            if number < 0:
                raise ValueError(f"Field '{field}' cannot be negative")
            row[field] = str(number)

        # Keep the label strictly binary so the confusion-matrix rows stay unambiguous.
        label = int(raw_row[LABEL_FIELD])
        if label not in (0, 1):
            raise ValueError("found_target must be 0 or 1")
        row[LABEL_FIELD] = str(label)
        return row

    @staticmethod
    def _row_key(row: dict[str, str]) -> tuple[str, ...]:
        """Build a stable key so an identical observation is not trained twice."""
        return tuple(row[field] for field in CSV_FIELDS)

    def _load_dataset(self) -> list[dict[str, str]]:
        """Load usable training examples from the selected CSV file.

        1. Open the CSV chosen by _get_dataset_path().
        2. Check that its header matches the fields this node expects.
        3. Read each remaining line and normalize its values with _normalise_row().
        4. Skip and log rows that are malformed instead of passing them to training.
        5. Return the valid rows for model training.
        """
        rows: list[dict[str, str]] = []
        with self.dataset_path.open("r", newline="", encoding="utf-8") as csv_file:
            reader = csv.DictReader(csv_file)

            # A matching header prevents the CSV and publisher from silently disagreeing.
            if tuple(reader.fieldnames or ()) != CSV_FIELDS:
                raise ValueError(
                    "Dataset columns must be exactly: " + ",".join(CSV_FIELDS)
                )

            # Keep valid rows and report individual bad lines without hiding which line failed.
            for line_number, raw_row in enumerate(reader, start=2):
                try:
                    rows.append(self._normalise_row(raw_row))
                except (TypeError, ValueError, KeyError) as error:
                    self.get_logger().warning(
                        f"Skipping invalid dataset row {line_number}: {error}"
                    )

        return rows

    @staticmethod
    def _features_for_row(row: dict[str, str]) -> dict[str, Any]:
        """Is basically what decides which is the training data fields that the model will use."""
        return {
            "target_class": row["target_class"],
            "surface_class": row["surface_class"],
            "surface_area_m2": float(row["surface_area_m2"]),
            "surface_height_m": float(row["surface_height_m"]),
            "other_object_count": int(row["other_object_count"]),
            "other_beverage_count": int(row["other_beverage_count"]),
        }

    @staticmethod
    def _new_model() -> Pipeline:
        """Create the actual model pipeline used to train and score surfaces.

        1. _features_for_row() supplies class names and numeric scene features.
        2. DictVectorizer turns text classes into numeric columns and leaves numeric
           measurements as numbers, so scikit-learn can use them together.
        3. DecisionTreeClassifier learns simple yes/no rules from those features.
           found_target is supplied separately as the answer during fit().
        4. max_depth=4 limits how many decisions a path through the tree can make,
           class_weight='balanced' compensates for unequal label counts, and the
           fixed random_state makes results repeatable.

        This method creates an unfitted pipeline. _train_model() fits it on the
        CSV examples, and the fitted pipeline later provides predict_proba().
        Those probabilities are estimates from the training leaves, not guarantees.
        """
        return Pipeline(
            steps=[
                # DictVectorizer one-hot encodes class names and keeps numbers numeric.
                ("features", DictVectorizer()),
                # A shallow tree is easier to interpret and less prone to memorizing a tiny seed set.
                (
                    "classifier",
                    DecisionTreeClassifier(
                        max_depth=4,
                        class_weight="balanced",
                        random_state=42,
                    ),
                ),
            ]
        )

    def _train_model(self, report_evaluation: bool) -> bool:
        """Check the labels, optionally evaluate, and train the live decision tree.

        Steps: 
            1) Make sure the data contains both found and not-found examples
            2) If learning phase =>
                2.1) Split the dataset in training set and test set
                2.2) Train the model and compute the predictions using test set
                2.3) Evaluate the performance metrics of the model 
            3) Re-create and re-train the model, by adding new features discovered (online approach)
            Return False if there is not enough balanced data to train yet
            
        """
        labels = [int(row[LABEL_FIELD]) for row in self.training_rows]
        label_counts = {label: labels.count(label) for label in set(labels)}

        # ---- Step 1) Checks of the data provided ----
        
        # Check if all the output assigned by the model are {0,1} and to have at least 2 samples per class
        if set(label_counts) != {0, 1} or min(label_counts.values()) < 2:
            self.get_logger().warning(
                "Need at least two positive and two negative rows before training; "
                f"currently have {label_counts}"
            )
            return False

        # ---- Step 2) Learning phase - Train and evaluate the temporary model ----

        # Extract the input from the training set to train the model
        features = [self._features_for_row(row) for row in self.training_rows]

        # Keep the startup evaluation separate from the final model fit 
        if report_evaluation:
            try:
                # ---- Step 2.1) Split the dataset (input x, output y) in 75% training set and 25% test set ----
                train_x, test_x, train_y, test_y = train_test_split(
                    features,
                    labels,
                    test_size=0.25,
                    random_state=42,
                    stratify=labels,
                )
            except ValueError as error:
                self.get_logger().warning(f"Could not make a stratified test split: {error}")
                return False

            # ---- Step 2.2) Train the model and compute its predictions ----
            
            # Create the istance of the model to train
            evaluation_model = self._new_model()
            
            # Train the model, by using the training set (x= features, y= related labels)
            evaluation_model.fit(train_x, train_y)
            
            # After the training -> compute the prediction 0/1 for each input of the test set
            predictions = evaluation_model.predict(test_x)
            
            # ---- Step 2.3) Compute the performance metrics of the model ----
            accuracy = accuracy_score(test_y, predictions)
            precision = precision_score(test_y, predictions, pos_label=1, zero_division=0)
            recall = recall_score(test_y, predictions, pos_label=1, zero_division=0)
            f1 = f1_score(test_y, predictions, pos_label=1, zero_division=0)

            matrix = confusion_matrix(test_y, predictions, labels=[0, 1])
            tn, fp, fn, tp = matrix.ravel()

            report = (
                "\n============================================================\n"
                f" MODEL EVALUATION (Train: {len(train_y)} | Test: {len(test_y)} samples)\n"
                "============================================================\n"
                " Confusion Matrix             | Pred: 0 (No) | Pred: 1 (Yes)\n"
                " -----------------------------------------------------------\n"
                f" True: 0 (Not Found)          | {tn:>7d} (TN) | {fp:>7d} (FP)\n"
                f" True: 1 (Found)              | {fn:>7d} (FN) | {tp:>7d} (TP)\n"
                " -----------------------------------------------------------\n"
                f" Accuracy  : {accuracy:.3f} ({accuracy * 100:5.1f}%)\n"
                f" Precision : {precision:.3f} ({precision * 100:5.1f}%)\n"
                f" Recall    : {recall:.3f} ({recall * 100:5.1f}%)\n"
                f" F1-Score  : {f1:.3f} ({f1 * 100:5.1f}%)\n"
                "============================================================"
            )
            self.get_logger().info(report)
            self.get_logger().warning(
                "The starter CSV is a tiny fixed-world seed; this evaluation is "
                "a pipeline check, not a reliable performance estimate."
            )

        # ---- Step 3) Re-create and re-train the model, by adding new features discovered (online approach) ----

        # Retrain the live model using every row, including later online observations => new pipeline that includes also the new features detected online
        self.model = self._new_model()
        self.model.fit(features, labels)
        self.get_logger().info(f"Decision tree trained with {len(self.training_rows)} rows")
        return True
    
    
    def _append_row(self, row: dict[str, str]) -> None:
        """Save a newly received sample so it is still available after a restart."""
        with self.dataset_path.open("a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            writer.writerow(row)

    def _on_training_sample(self, message: String) -> None:
        """Handle one CSV row published by TIAGO.

        1. Read the message as a CSV row and check that it has the expected fields.
        2. Clean and validate its values using _normalise_row().
        3. Ignore the row if this exact example is already in the dataset.
        4. Append a new row to the writable CSV and add it to the in-memory data.
        5. Retrain the live model using all rows collected so far.

        The topic message is one data row only. it does not contain the CSV header.
        Invalid rows and file-write failures are logged and ignored.
        """
        try:
            # csv.reader handles commas and quoted fields in the published string.
            parsed_rows = list(csv.reader([message.data]))
            if len(parsed_rows) != 1 or len(parsed_rows[0]) != len(CSV_FIELDS):
                raise ValueError(f"Expected {len(CSV_FIELDS)} comma-separated fields")

            # Convert the wire row into named fields before validating its values.
            # a wire row is a list of strings seperated by only commas, no header
            raw_row = dict(zip(CSV_FIELDS, parsed_rows[0]))
            row = self._normalise_row(raw_row)
        except (csv.Error, TypeError, ValueError, KeyError) as error:
            # Reject malformed samples without stopping the ROS node.
            self.get_logger().warning(f"Ignoring invalid training sample: {error}")
            return

        # Skip exact duplicates, which can arrive after a tree or node restart.
        row_key = self._row_key(row)
        if row_key in self.seen_rows:
            self.get_logger().debug("Ignoring a duplicate training sample")
            return

        # Save to disk first so the new example survives a later node restart.
        try:
            self._append_row(row)
        except OSError as error:
            self.get_logger().error(f"Could not append sample to {self.dataset_path}: {error}")
            return

        # Keep the in-memory rows and duplicate-check set in sync with the CSV.
        self.seen_rows.add(row_key)
        self.training_rows.append(row)
        self.get_logger().info(
            f"Added sample for {row['target_object']} on {row['surface_id']}; "
            f"dataset now has {len(self.training_rows)} rows"
        )

        # Refit after adding the new row --> skip the startup-only confusion-matrix evaluation.
        self._train_model(report_evaluation=False)

    def predict_probabilities(self, target_class: str, candidate_rows: list[dict[str, Any]],) -> list[float]:
        """Return the model's probability that the exact target is on each candidate."""
        if self.model is None:
            raise RuntimeError("The decision tree is not trained yet")

        # IDs and checked-state are intentionally absent. Only class and context are scored.
        features = [
            {
                "target_class": target_class,
                "surface_class": row["surface_class"],
                "surface_area_m2": float(row["surface_area_m2"]),
                "surface_height_m": float(row["surface_height_m"]),
                "other_object_count": int(row["other_object_count"]),
                "other_beverage_count": int(row["other_beverage_count"]),
            }
            for row in candidate_rows
        ]

        # Find which predict_proba column corresponds to the positive label, 1.
        classifier = self.model.named_steps["classifier"]
        positive_column = list(classifier.classes_).index(1)
        return [float(probability) for probability in self.model.predict_proba(features)[:, positive_column]]

    def _on_predict_surface(self, request: PredictPlacementSurface.Request, response: PredictPlacementSurface.Response,) -> PredictPlacementSurface.Response:
        """Choose the highest-scoring surface from the candidates sent by the BT.

        1. Prepare a failure response in case the request cannot be answered.
        2. Check that the model and target information are available.
        3. Check that every candidate feature array lines up with surface_ids.
        4. Remove surfaces already checked for this target.
        5. Score the remaining surfaces and return the ID with the highest probability.

        The BT client supplies the candidates. this callback only filters and ranks them.
        """
        # Start with a clear failure result. success is set only after a candidate is ranked.
        response.success = False
        response.predicted_surface = ""
        response.predicted_probability = 0.0

        # Without a fitted tree, there are no probabilities to return.
        if self.model is None:
            response.message = "The model is not trained. add positive and negative CSV examples first."
            return response

        # Keep the exact object for the caller, but require its class for model scoring.
        if not request.target_object.strip() or not request.target_class.strip():
            response.message = "Both target_object and target_class are required."
            return response

        # Each array uses the same index to describe one candidate surface.
        candidate_lengths = {
            len(request.surface_ids),
            len(request.surface_classes),
            len(request.surface_area_m2),
            len(request.surface_height_m),
            len(request.other_object_count),
            len(request.other_beverage_count),
        }
        if len(candidate_lengths) != 1:
            response.message = "Candidate surface feature arrays have different lengths."
            return response

        # Make the checked IDs quick to test while filtering the candidate list.
        checked = set(request.checked_surfaces)
        candidate_rows: list[dict[str, Any]] = []
        candidate_ids: list[str] = []
        for index, surface_id in enumerate(request.surface_ids):
            # A checked surface must not be sent back as the next place to search.
            if not surface_id or surface_id in checked:
                continue

            # Keep each surface ID beside its features so the winning score maps back to it.
            candidate_ids.append(surface_id)
            candidate_rows.append(
                {
                    "surface_class": request.surface_classes[index],
                    "surface_area_m2": request.surface_area_m2[index],
                    "surface_height_m": request.surface_height_m[index],
                    "other_object_count": request.other_object_count[index],
                    "other_beverage_count": request.other_beverage_count[index],
                }
            )

        # if there are no unchecked candidates, there is no useful service result.
        if not candidate_ids:
            response.message = "No unchecked candidate surfaces were provided."
            return response

        # Score only the target class and context features. IDs identify candidates but are not model inputs.
        probabilities = self.predict_probabilities(request.target_class, candidate_rows)

        # Find the largest probability and use its position to select the matching surface ID.
        best_index = max(range(len(candidate_ids)), key=probabilities.__getitem__)
        response.success = True
        response.predicted_surface = candidate_ids[best_index]
        response.predicted_probability = probabilities[best_index]
        response.message = "Returned the highest-probability unchecked surface."
        self.get_logger().info(
            f"For {request.target_object}, predicted {response.predicted_surface} "
            f"with probability {response.predicted_probability:.3f}"
        )
        return response


def main(args: list[str] | None = None) -> None:
    """Start the continuously running ROS 2 learner and serve until shutdown."""
    rclpy.init(args=args)
    node = PlacementLearningNode()
    try:
        # One executor handles both incoming training samples and prediction requests.
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Learning node stopped by keyboard interrupt")
    finally:
        # Release ROS resources cleanly before the process exits.
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
