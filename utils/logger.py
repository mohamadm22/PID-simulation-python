"""
Experiment Logger
=================
Saves simulation data to CSV and metadata to JSON for later analysis.
"""
from __future__ import annotations

import csv
import json
import os
import time
from datetime import datetime
from typing import Dict, Any, List


class ExperimentLogger:
    """
    Handles file I/O for recording experiment results.
    """

    def __init__(self, base_dir: str = "logs") -> None:
        self.base_dir = base_dir
        if not os.path.exists(base_dir):
            os.makedirs(base_dir)

    def save_run(self, name: str, config: Dict[str, Any], data_points: List['SimDataPoint']) -> str:
        """
        Save a full simulation run.
        
        Parameters
        ----------
        name : str
            Experiment name (e.g. 'pid_tuning_1')
        config : dict
            The parameters used for this run.
        data_points : list
            The history of SimDataPoints from the engine.
        
        Returns
        -------
        str
            Path to the saved CSV.
        """
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_id = f"{name}_{timestamp}"
        
        # 1. Save Metadata (JSON)
        meta_path = os.path.join(self.base_dir, f"{run_id}_meta.json")
        with open(meta_path, 'w') as f:
            json.dump(config, f, indent=4)
            
        # 2. Save Data (CSV)
        csv_path = os.path.join(self.base_dir, f"{run_id}_data.csv")
        
        if not data_points:
            return csv_path
            
        # Flatten the multi-controller data structure for CSV
        # Headers: time, setpoint, Primary_output, Primary_error, Primary_control, ...
        controllers = list(data_points[0].results.keys())
        headers = ["time", "setpoint"]
        for ctrl in controllers:
            headers.extend([f"{ctrl}_output", f"{ctrl}_error", f"{ctrl}_control"])
            
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(headers)
            
            for pt in data_points:
                row = [pt.time, pt.setpoint]
                for ctrl in controllers:
                    res = pt.results.get(ctrl, {"output": 0, "error": 0, "control": 0})
                    row.extend([res["output"], res["error"], res["control"]])
                writer.writerow(row)
                
        return csv_path
