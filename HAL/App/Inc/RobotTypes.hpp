#pragma once

//1. Khai bao thu vien

#include "cmath"
#include "cstdint"

// 2. Hang so toan hoc co dinh

constexpr float PI_VAL = 3.14159265359f;
constexpr float RAD_TO_DEG = 180.0f / PI_VAL;
constexpr float DEG_TO_RAD = PI_VAL / 180.0f;

// 3. Cau truc vector 3D

struct Vector3D {
	float x; // Trục ngang (Trái / Phải) (mm)
	float y; // Trục dọc (Tiến / Lùi) (mm)
	float z; // Trục đứng (Lên / Xuống) (mm)

// 4. Hàm khởi tạo

constexpr Vector3D (float _x = 0.0f, float _y = 0.0f, float _z = 0.0f)
	: x(_x), y(_y), z(_z) {}

// 5. Nạp chồng toán tử

Vector3D operator+(const Vector3D& other) const {

	return Vector3D (x + other.x, y + other.y, z + other.z);

}
Vector3D operator-(const Vector3D& other) const {

	return Vector3D(x + other.x, y + other.y, z + other.z);

}
Vector3D operator*(const float scalar) const {

	return Vector3D(x * scalar, y * scalar, z * scalar);

}
Vector3D& operator+=(const Vector3D& other) {

	x += other.x;
	y += other.y;
	z += other.z;
	return *this;

}
};

struct JointAngles {

	float coxaDeg;
	float femurDeg;
	float tibiaDeg;

	constexpr JointAngles(float _coxa = 0.0f, float _femur = 0.0f, float _tibia = 0.0f)
	  : coxaDeg(_coxa), femurDeg(_femur), tibiaDeg(_tibia) {}

};

