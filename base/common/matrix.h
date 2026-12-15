/**
 ******************************************************************************
 * @file    matrix.cpp/h
 * @brief   Matrix/vector calculation. 矩阵/向量运算
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef MATRIX_H
#define MATRIX_H

void Matrix33fTrans(float mat[3][3], float res[3][3]);
void Matrix33fMultVector3f(float mat[3][3], const float vec[3], float res[3]);
void Vector3fAdd(const float a[3], const float b[3], float res[3]);
void Vector3fSub(const float a[3], const float b[3], float res[3]);
void Vector3fCross(const float a[3], const float b[3], float res[3]);
float Vector3fNorm(const float vec[3]);
void Vector4fUnit(const float vec[4], float res[4]);

#endif  // MATRIX_H
