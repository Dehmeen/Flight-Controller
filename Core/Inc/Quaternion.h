/*
 * Quaternion.h
 *
 *  Created on: Sep 29, 2026
 *      Author: dehmen
 */

#ifndef INC_QUATERNION_H_
#define INC_QUATERNION_H_

typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quaternion;

void Quat_Mult(const Quaternion *q1, const Quaternion *q2, Quaternion *result);
void Quat_Normalize(Quaternion *q);

#endif /* INC_QUATERNION_H_ */
