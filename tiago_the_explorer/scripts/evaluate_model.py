'''
    Script Python used to compute the evaluation metrics of the model and plot them 

    This script replicates the exact preprocessing and DecisionTreeClassifier pipeline used in learning_node.py
    => evaluates it with Leave-One-Out Cross-Validation (LOOCV) and stores in 'scripts/eval_plots/':
        - '.png' of the DT
        - '.png' of the confusion matrix (+ other metrics)
        
    See:
        - https://scikit-learn.org/stable/modules/generated/sklearn.model_selection.LeaveOneOut.html
    
    Use AI for:
        - Understanding how to apply the LOOCV process in this context
        - General support and debugging
        - Formatting plots and log output cleanly
'''

import argparse
import csv
import os
from pathlib import Path
from typing import Any
import matplotlib.pyplot as plt
import numpy as np
from sklearn.feature_extraction import DictVectorizer
from sklearn.metrics import (
    ConfusionMatrixDisplay,
    accuracy_score,
    confusion_matrix,
    f1_score,
    precision_score,
    recall_score,
)
from sklearn.model_selection import LeaveOneOut, cross_val_predict
from sklearn.pipeline import Pipeline
from sklearn.tree import DecisionTreeClassifier, plot_tree

# Exact CSV column order expected from '.csv' (NOTE: must match learning_node.py)
CSV_FIELDS= (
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

# ------------------------------- UTILITY FUNCTIONS -------------------------------

# Return the default '.csv' path, updated by the learning node
def default_csv_path() -> Path:
    # NOTE: Respect ROS_HOME if set, else '~/.ros'
    ros_home= Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros"))).expanduser()
    return ros_home / "tiago_the_explorer" / "placement_training_data.csv"


# Return the default directory where store the plots -> 'eval_plots/' inside the same folder as this '.py' ='scripts/'
def default_output_dir() -> Path:
    return Path(__file__).resolve().parent / "eval_plots"



# Load the '.csv' dataset and split it into inputs (features) and labels (targets) =0/1
def load_data(csv_path: Path) -> tuple[list[dict[str, Any]], list[int]]:
    
    features: list[dict[str, Any]]= []
    labels: list[int]= []

    # Open the file in read-mode
    with csv_path.open("r", newline="", encoding="utf-8") as f:
        
        # Define the file reader
        reader= csv.DictReader(f)

        # Check that the schema in '.csv' match the expected CSV_FIELDS
        if tuple(reader.fieldnames or ())!=CSV_FIELDS:
            raise ValueError(f"Unexpected CSV header: {reader.fieldnames}")

        # Loop through each row of the file
        for row in reader:
            # Keep only the 6 model features 
            # Exclude target_object, surface_id and found_target => DT can generalize
            features.append(
                {
                    "target_class": row["target_class"].strip(),
                    "surface_class": row["surface_class"].strip(),
                    "surface_area_m2": float(row["surface_area_m2"]),
                    "surface_height_m": float(row["surface_height_m"]),
                    "other_object_count": int(row["other_object_count"]),
                    "other_beverage_count": int(row["other_beverage_count"]),
                }
            )
            # Define found_target => =1 if found, else 0
            labels.append(int(row["found_target"]))

    return features, labels


# Create the same scikit-learn pipeline used in learning_node.py
def build_pipeline() -> Pipeline:

    return Pipeline(
        steps=[
            # One-hot encode categorical fields (target_class, surface_class)
            # and keep numeric fields untouched. sparse=False is required for plot_tree.
            ("features", DictVectorizer(sparse=False)),
            # Shallow decision tree with balanced class weights (since 0s outnumber 1s)
            # and fixed random_state for reproducible splits and plots.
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
    

# ----------------------------------- MAIN -----------------------------------
'''
    Steps:
        1) Load the dataset and split it
        2) Leave-One-Out Cross-Validation
        3) Fit the full model on all rows
        4) Plot the standard metrics
        5) Plot the DT 
        6) Plot the confusion matrix
    Store the figures in the directory indicated by CLI (or in the default path)
'''



def main() -> None:
    
    # Parse CLI arguments (optional overrides for '.csv' path and output folder) ----
    parser = argparse.ArgumentParser(description="Evaluate Decision Tree and save plots")
    parser.add_argument("--csv", type=Path, default=default_csv_path(), help="Path to CSV dataset")
    parser.add_argument("--out", type=Path, default=default_output_dir(), help="Output folder for PNGs")
    args= parser.parse_args()

    if not args.csv.is_file():
        raise FileNotFoundError(f"CSV not found: {args.csv}")

    # Create 'scripts/eval_plots/' if it does not exist yet
    args.out.mkdir(parents=True, exist_ok=True)

    # ---- Step 1) Load dataset into feature dicts and a NumPy array of 0/1 labels ----
    features, labels = load_data(args.csv)
    y_true= np.array(labels)

    # ---- 2) Leave-One-Out Cross-Validation (LOOCV) ----
    '''
        Small dataset (13 rows) => standard 75/25 split leaves too few test samples...
        => LOOCV trains on N-1 rows and tests on the unique held-out row, repeating N times
    '''
    
    # Compute the output predicted from the model, by using the features in '.csv'
    loo= LeaveOneOut()
    y_pred= cross_val_predict(build_pipeline(), features, y_true, cv=loo)

    # Compute standard classification metrics on the positive class (found_target=1)
    accuracy= accuracy_score(y_true, y_pred)
    precision= precision_score(y_true, y_pred, pos_label=1, zero_division=0)
    recall= recall_score(y_true, y_pred, pos_label=1, zero_division=0)
    f1_score_var= f1_score(y_true, y_pred, pos_label=1, zero_division=0)
    confusion_matrix_var= confusion_matrix(y_true, y_pred, labels=[0, 1])

    # ---- Step 3) Plot the standard metrics ----

    # Print a clean summary to the terminal
    print(f"\nDataset: {args.csv} ({len(y_true)} rows | Pos: {int(y_true.sum())}, Neg: {int((y_true == 0).sum())})")
    print("=== LOOCV Evaluation ===")
    print(f"Accuracy : {accuracy:.3f} ({accuracy * 100:.1f}%)")
    print(f"Precision: {precision:.3f} ({precision * 100:.1f}%)")
    print(f"Recall   : {recall:.3f} ({recall * 100:.1f}%)")
    print(f"F1-Score : {f1_score_var:.3f} ({f1_score_var * 100:.1f}%)")
    print("Confusion Matrix (rows=True, cols=Pred):\n", confusion_matrix_var)

    # ---- Step 4) Fit the full model on all rows (matches the live model in learning_node.py) ----
    full_model= build_pipeline()
    full_model.fit(features, y_true)

    # Extract the fitted vectorizer and tree to inspect feature names and importances
    vectorizer: DictVectorizer = full_model.named_steps["features"]
    clf: DecisionTreeClassifier = full_model.named_steps["classifier"]
    feature_names = list( vectorizer.get_feature_names_out() if hasattr(vectorizer, "get_feature_names_out") else vectorizer.get_feature_names())

    # ---- Step 5) Plot the Decision Tree visualization ----
    fig_tree, ax_tree = plt.subplots(figsize=(14, 7), dpi=200)
    plot_tree(
        clf,
        feature_names=feature_names,
        class_names=["Not Found (0)", "Found (1)"],
        filled=True,   # Color nodes by majority class
        rounded=True,  # Rounded box corners for cleaner visuals
        fontsize=9,
        ax=ax_tree,
    )
    ax_tree.set_title(f"Decision Tree (n={len(y_true)} samples, max_depth=4)", fontsize=13)
    fig_tree.tight_layout()


    # Store the figure in the directory
    tree_path = args.out / "decision_tree.png"
    fig_tree.savefig(tree_path, dpi=200)
    plt.close(fig_tree)

    # ---- 6) Plot the confusion matrix ----
    fig_sum, (ax_cm, ax_fi) = plt.subplots(1, 2, figsize=(13, 5), dpi=200)

    # Left panel: Confusion Matrix from LOOCV predictions
    disp = ConfusionMatrixDisplay(confusion_matrix=confusion_matrix_var, display_labels=["Not Found (0)", "Found (1)"])
    disp.plot(ax=ax_cm, cmap="Blues", values_format="d")
    ax_cm.set_title(
        f"LOOCV Confusion Matrix (n={len(y_true)})\n"
        f"Acc={accuracy:.2f} | Prec={precision:.2f} | Rec={recall:.2f} | F1={f1_score_var:.2f}",
        fontsize=11,
    )

    # Right panel: Gini feature importances sorted from lowest to highest
    importances = clf.feature_importances_
    order = np.argsort(importances)
    ax_fi.barh([feature_names[i] for i in order], importances[order], color="#2b6cb0")
    ax_fi.set_xlabel("Gini Importance")
    ax_fi.set_title("Feature Importance (Full Model)", fontsize=11)
    ax_fi.set_xlim(0, max(0.1, float(importances.max()) * 1.15))
    ax_fi.grid(axis="x", linestyle="--", alpha=0.4)

    # Store the figure in the directory
    fig_sum.tight_layout()
    summary_path = args.out / "evaluation_summary.png"
    fig_sum.savefig(summary_path, dpi=200)
    plt.close(fig_sum)

    print(f"\nSaved plots to:\n  - {tree_path}\n  - {summary_path}\n")


if __name__ == "__main__":
    main()