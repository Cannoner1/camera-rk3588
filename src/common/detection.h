/* SPDX-License-Identifier: MIT */

#ifndef DETECTION_H
#define DETECTION_H

struct Detection {
    float x1 = 0.0f;
    float y1 = 0.0f;
    float x2 = 0.0f;
    float y2 = 0.0f;
    float score = 0.0f;
    int cls = 0;
};

#endif /* DETECTION_H */
