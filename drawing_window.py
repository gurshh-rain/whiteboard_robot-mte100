import csv
import tkinter as tk
from pathlib import Path
from tkinter import filedialog


def smooth_points(points, passes=2):
    result = points

    for _ in range(passes):
        if len(result) < 3:
            return result

        closed = result[0] == result[-1]
        source = result[:-1] if closed else result
        smoothed = []

        for i in range(len(source)):
            if not closed and (i == 0 or i == len(source) - 1):
                smoothed.append(source[i])
            else:
                previous = source[(i - 1) % len(source)]
                current = source[i]
                following = source[(i + 1) % len(source)]
                x = (previous[0] + 2 * current[0] + following[0]) / 4
                y = (previous[1] + 2 * current[1] + following[1]) / 4
                smoothed.append((int(x), int(y)))

        if closed:
            smoothed.append(smoothed[0])

        result = smoothed

    return result


class DrawingWindow:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Path Drawer")
        self.root.minsize(700, 500)

        self.strokes = []
        self.current_stroke = []
        self.last_x = None
        self.last_y = None

        toolbar = tk.Frame(root, padx=10, pady=10)
        toolbar.pack(fill=tk.X)

        tk.Button(toolbar, text="Clear", command=self.clear).pack(side=tk.LEFT)
        tk.Button(toolbar, text="Save Path", command=self.save_path).pack(
            side=tk.LEFT, padx=(8, 0)
        )
        tk.Button(toolbar, text="Export to C++", command=self.export_to_cpp).pack(
            side=tk.LEFT, padx=(8, 0)
        )

        self.status = tk.Label(toolbar, text="Click and drag to draw")
        self.status.pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(
            root,
            width=800,
            height=600,
            background="white",
            cursor="crosshair",
            highlightthickness=1,
            highlightbackground="#888888",
        )
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        self.canvas.bind("<ButtonPress-1>", self.start_stroke)
        self.canvas.bind("<B1-Motion>", self.draw)
        self.canvas.bind("<ButtonRelease-1>", self.end_stroke)

    def start_stroke(self, event):
        self.last_x = event.x
        self.last_y = event.y
        self.current_stroke = [[event.x, event.y]]

    def draw(self, event):
        if self.last_x is None or self.last_y is None:
            return

        self.canvas.create_line(
            self.last_x,
            self.last_y,
            event.x,
            event.y,
            fill="black",
            width=3,
            capstyle=tk.ROUND,
            smooth=True,
        )
        self.current_stroke.append([event.x, event.y])
        self.last_x = event.x
        self.last_y = event.y
        self.status.config(text=f"{len(self.current_stroke)} points")

    def end_stroke(self, event):
        if self.current_stroke:
            self.current_stroke.append([event.x, event.y])
            self.strokes.append(self.current_stroke)
        self.current_stroke = []
        self.last_x = None
        self.last_y = None
        self.status.config(text=f"{len(self.strokes)} stroke(s)")

    def clear(self):
        self.canvas.delete("all")
        self.strokes = []
        self.current_stroke = []
        self.last_x = None
        self.last_y = None
        self.status.config(text="Click and drag to draw")

    def save_path(self):
        if not self.strokes:
            self.status.config(text="Draw a path before saving")
            return

        path = filedialog.asksaveasfilename(
            title="Save robot path",
            initialfile="drawing_path.csv",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")],
        )
        if not path:
            return

        with Path(path).open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["stroke", "point", "x", "y"])
            for stroke_number, stroke in enumerate(self.strokes):
                for point_number, point in enumerate(stroke):
                    writer.writerow(
                        [stroke_number, point_number, point[0], point[1]]
                    )
        self.status.config(text=f"Saved {Path(path).name}")
        self.last_saved_path = path

    def export_to_cpp(self):
        if not hasattr(self, 'last_saved_path'):
            self.status.config(text="Save CSV first!")
            return

        header_path = filedialog.asksaveasfilename(
            title="Export C++ Header",
            initialfile="path_data.h",
            defaultextension=".h",
            filetypes=[("Header files", "*.h")],
        )
        if not header_path:
            return

        try:
            cpp_content = "#ifndef PATH_DATA_H\n#define PATH_DATA_H\n\n"
            cpp_content += "struct PathPoint {\n"
            cpp_content += "    int stroke;\n"
            cpp_content += "    int point;\n"
            cpp_content += "    int x;\n"
            cpp_content += "    int y;\n"
            cpp_content += "};\n\n"

            cpp_content += "const PathPoint ROBOT_PATH[] = {\n"

            points_count = 0
            strokes = {}
            with open(self.last_saved_path, mode="r") as file:
                reader = csv.DictReader(file)
                for row in reader:
                    stroke_number = int(row["stroke"])
                    if stroke_number not in strokes:
                        strokes[stroke_number] = []
                    strokes[stroke_number].append((int(row["x"]), int(row["y"])))

            for stroke_number, stroke in strokes.items():
                smoothed_stroke = smooth_points(stroke)
                for point_number, point in enumerate(smoothed_stroke):
                    cpp_content += (
                        f"    {{{stroke_number}, {point_number}, "
                        f"{point[0]}, {point[1]}}},\n"
                    )
                    points_count += 1

            cpp_content += "};\n\n"
            cpp_content += f"const int PATH_POINTS_COUNT = {points_count};\n"
            cpp_content += "#endif"

            with open(header_path, "w") as f:
                f.write(cpp_content)

            self.status.config(text=f"Exported to {Path(header_path).name}")
        except Exception as e:
            self.status.config(text=f"Error exporting: {str(e)}")


def main():
    root = tk.Tk()
    DrawingWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()
