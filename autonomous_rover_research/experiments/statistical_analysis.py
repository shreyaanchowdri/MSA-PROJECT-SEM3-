"""
Statistical aggregation, confidence intervals, and hypothesis testing on experimental metrics.
"""

from typing import List, Dict, Any, Optional
import os
import json
import numpy as np
import pandas as pd
from scipy import stats
from .metrics import PerformanceMetrics


class StatisticalAnalyzer:
    """
    Computes summary statistics, standard deviations, and 95% confidence intervals
    across experimental trials comparing algorithms M1-M4.
    """

    def __init__(self, metrics_records: Optional[List[Dict[str, Any]]] = None):
        self.records = metrics_records or []
        self.df = pd.DataFrame(self.records) if self.records else pd.DataFrame()

    @classmethod
    def from_processed_json(cls, json_path: str = "results/processed/batch_experiment_summary.json") -> "StatisticalAnalyzer":
        if os.path.exists(json_path):
            with open(json_path, "r") as f:
                data = json.load(f)
            return cls(data)
        return cls([])

    def compute_summary_table(self, group_by: str = "algorithm_id") -> pd.DataFrame:
        """
        Computes mean +/- std for key metrics grouped by algorithm or scenario.
        """
        if self.df.empty:
            return pd.DataFrame()

        numeric_cols = [
            "goal_success", "collision", "min_clearance", "path_length",
            "travel_time", "max_deviation", "recovery_time", "target_switches",
            "unnecessary_switches_prevented", "emergency_stops", "mean_comp_time_ms"
        ]

        summary_rows = []
        for grp_val, group in self.df.groupby(group_by):
            row = {group_by: grp_val, "trials_count": len(group)}
            for col in numeric_cols:
                if col in group.columns:
                    vals = group[col].dropna().values
                    if len(vals) > 0:
                        m = float(np.mean(vals))
                        s = float(np.std(vals, ddof=1)) if len(vals) > 1 else 0.0
                        ci95 = 1.96 * (s / np.sqrt(len(vals))) if len(vals) > 1 else 0.0
                        row[f"{col}_mean"] = round(m, 3)
                        row[f"{col}_std"] = round(s, 3)
                        row[f"{col}_ci95"] = round(ci95, 3)
            summary_rows.append(row)

        return pd.DataFrame(summary_rows)

    def export_summary_csv(self, output_path: str = "results/processed/algorithm_comparison_summary.csv") -> None:
        table = self.compute_summary_table("algorithm_id")
        if not table.empty:
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            table.to_csv(output_path, index=False)
