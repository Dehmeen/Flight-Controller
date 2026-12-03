/*
 * Quaternion.c
 *
 *  Created on: Sep 29, 2026
 *      Author: dehmen
 */


#include "Quaternion.h"

void Quat_Mult(const Quaternion *q1, const Quaternion *q2, Quaternion *result)
{
    result->w = q1->w*q2->w
              - q1->x*q2->x
              - q1->y*q2->y
              - q1->z*q2->z;

    result->x = q1->w*q2->x
              + q1->x*q2->w
              + q1->y*q2->z
              - q1->z*q2->y;

    result->y = q1->w*q2->y
              - q1->x*q2->z
              + q1->y*q2->w
              + q1->z*q2->x;

    result->z = q1->w*q2->z
              + q1->x*q2->y
              - q1->y*q2->x
              + q1->z*q2->w;
}

void Quat_Normalize(Quaternion *q)
{
    float norm = sqrtf(
        q->w * q->w +
        q->x * q->x +
        q->y * q->y +
        q->z * q->z
    );

    if (norm > 0.0f)
    {
        q->w /= norm;
        q->x /= norm;
        q->y /= norm;
        q->z /= norm;
    }
}
