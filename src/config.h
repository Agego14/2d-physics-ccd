#pragma once

// Параметры мира и физики. Размеры — в пикселях, время — в секундах.

constexpr float WIDTH = 1200.f;    // ширина мира
constexpr float HEIGHT = 720.f;    // высота окна
constexpr float FLOOR_Y = 600.f;   // верхняя кромка пола
constexpr float PANEL_Y = 620.f;   // линия нижней панели

constexpr float PHYSICS_HZ = 60.f;  // частота обычных тел
constexpr float FAST_HZ = 240.f;    // частота быстрых тел в multi-rate
constexpr float DT = 1.f / PHYSICS_HZ;                           // шаг обычных тел
constexpr int SUBSTEPS = static_cast<int>(FAST_HZ / PHYSICS_HZ);  // 4 подшага на тик
constexpr float GRAVITY = 900.f;    // ускорение свободного падения, px/с²

constexpr float BULLET_SPEED = 2000.f;  // скорость снаряда, px/с
constexpr float BULLET_SIZE = 14.f;     // сторона квадратного снаряда
constexpr float WALL_X = 600.f;         // центр тонкой стенки
constexpr float WALL_W = 10.f;          // толщина стенки
constexpr float WALL_TOP = 120.f;       // верх стенки

// Как мир обновляет тела.
enum class Mode {
    Discrete,   // один шаг 1/60, пересечения проверяются в конце шага
    MultiRate,  // обычные 60 Гц, быстрые — 4 подшага по 1/240
    CCD         // для снарядов ищется момент контакта внутри шага
};

// Демонстрационные сцены; номер — это клавиша.
enum class Scene { Wall = 4, Pair = 5, Columns = 6, Stack = 7, TwoNormal = 8, TwoFast = 9 };
