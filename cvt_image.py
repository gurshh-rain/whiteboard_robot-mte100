import cv2 as cv
from pathlib import Path


def smooth_points(points, passes=2):
    result = points

    for _ in range(passes):
        if len(result) < 3:
            return result

        source = result[:-1]
        smoothed = []

        for i in range(len(source)):
            previous = source[(i - 1) % len(source)]
            current = source[i]
            following = source[(i + 1) % len(source)]
            x = (previous[0] + 2 * current[0] + following[0]) / 4
            y = (previous[1] + 2 * current[1] + following[1]) / 4
            smoothed.append((int(x), int(y)))

        smoothed.append(smoothed[0])
        result = smoothed

    return result


project_folder = Path(__file__).resolve().parent
image = cv.imread(str(project_folder / "test.png"), cv.IMREAD_GRAYSCALE)

blur = cv.GaussianBlur(image, (11,11), 0)
output_img = cv.Canny(blur, threshold1=100, threshold2=200)

contours, hierarchy = cv.findContours(
    output_img, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE
)

image_paths = []
for contour in contours:
    if cv.arcLength(contour, True) >= 500:
        simplified = cv.approxPolyDP(contour, 10, True)
        points = []
        for point in simplified:
            points.append((int(point[0][0]), int(point[0][1])))
        if len(points) > 1:
            points.append(points[0])
            image_paths.append(smooth_points(points))

header_path = project_folder / "src" / "image_path_data.h"
with header_path.open("w", encoding="utf-8") as file:
    file.write("#ifndef IMAGE_PATH_DATA_H\n")
    file.write("#define IMAGE_PATH_DATA_H\n\n")
    file.write("struct ImagePathPoint {\n")
    file.write("    int stroke;\n")
    file.write("    int point;\n")
    file.write("    int x;\n")
    file.write("    int y;\n")
    file.write("};\n\n")
    file.write("const ImagePathPoint IMAGE_PATH[] = {\n")

    point_count = 0
    for stroke_number, path in enumerate(image_paths):
        for point_number, point in enumerate(path):
            file.write(
                f"    {{{stroke_number}, {point_number}, "
                f"{point[0]}, {point[1]}}},\n"
            )
            point_count += 1

    file.write("};\n\n")
    file.write(f"const int IMAGE_PATH_POINTS_COUNT = {point_count};\n\n")
    file.write("#endif\n")

cv.imwrite(str(project_folder / "output_edges.png"), output_img)
print(f"Exported {point_count} points to {header_path}")

cv.imshow("output", output_img)
cv.waitKey(0)
cv.destroyAllWindows()
