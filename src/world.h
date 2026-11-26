#pragma once

#include <vector>

#include <SFML/Graphics.hpp>

#include "config.h"

// Тело — прямоугольник без вращения (AABB).
// Масса и упругость зависят только от группы: снаряд лёгкий и упругий.
struct Body {
    sf::FloatRect box;     // положение и размеры
    sf::Vector2f vel;      // скорость, px/с
    sf::Vector2f prevPos;  // позиция в начале шага — для плавной отрисовки
    bool fast = false;     // true — снаряд: 240 Гц, малый вес, упругий
    bool bounced = false;  // снаряд уже отскакивал от стенки

    float restitution() const { return fast ? 1.f : 0.2f; }  // коэффициент восстановления
    float invMass() const { return fast ? 4.f : 1.f; }       // 1/m: снаряд в 4 раза легче
};

// Мир: неподвижная геометрия и два набора тел.
// Разделение на наборы — суть multi-rate: у каждого свой шаг обновления.
struct World {
    std::vector<sf::FloatRect> walls;    // walls[0] — пол, остальные — опоры и стены
    std::vector<Body> normal;            // обычные тела, 60 Гц
    std::vector<Body> fast;              // снаряды, 60 Гц или 4 × 240 Гц
    std::vector<sf::Vector2f> startPos;  // стартовые позиции — чтобы понять, разрушен ли стек

    Mode mode = Mode::Discrete;
    Scene scene = Scene::Wall;

    int tunnelings = 0;      // сколько раз снаряд прошёл сквозь тонкую стенку
    int fastNormalHits = 0;  // сколько раз снаряд ударил обычное тело

    void load(Scene s);   // расставить тела и опоры для сцены
    void step(float dt);  // один тик физики
};
