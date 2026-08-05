from pathlib import Path
from datetime import datetime
import csv


class InspectionLogger:

    def __init__(self, save_dir="inspection_logs"):

        self.save_dir = Path(save_dir)
        self.save_dir.mkdir(exist_ok=True)

        self.csv_path = self.save_dir / "inspection.csv"

        if not self.csv_path.exists():

            with open(self.csv_path, "w", newline="") as f:

                writer = csv.writer(f)

                writer.writerow([
                    "datetime",
                    "waypoint",
                    round("temperature",1),
                    round("humidity",1),
                    "flame",
                    "image"
                ])

    def save(
        self,
        waypoint,
        temperature,
        humidity,
        flame,
        image
    ):

        now = datetime.now()

        with open(self.csv_path, "a", newline="") as f:

            writer = csv.writer(f)

            writer.writerow([
                now.strftime("%Y-%m-%d %H:%M:%S"),
                waypoint,
                temperature,
                humidity,
                flame,
                image
            ])