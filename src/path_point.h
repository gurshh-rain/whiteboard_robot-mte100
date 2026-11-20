#ifndef PATH_POINT_H
#define PATH_POINT_H

struct PathPoint {
    int stroke;
    int point;
    int x;
    int y;
};

struct PathView {
    const PathPoint *points;
    int count;
};

#endif
