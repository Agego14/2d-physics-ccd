#include "world.h"

#include <algorithm>
#include <cmath>

namespace {

// ------------------------------- физика -----------------------------------

// Пересечение двух AABB.
// Возвращает нормаль от a к b и глубину по самой «дешёвой» оси:
// из двух перекрытий (по X и по Y) берём меньшее — по нему проще раздвинуть.
bool overlap(const sf::FloatRect& a, const sf::FloatRect& b, sf::Vector2f& normal, float& depth) {
    const float ox = std::min(a.left + a.width, b.left + b.width) - std::max(a.left, b.left);
    const float oy = std::min(a.top + a.height, b.top + b.height) - std::max(a.top, b.top);
    if (ox <= 0.f || oy <= 0.f) return false;

    if (ox < oy) {
        normal = {a.left < b.left ? 1.f : -1.f, 0.f};
        depth = ox;
    } else {
        normal = {0.f, a.top < b.top ? 1.f : -1.f};
        depth = oy;
    }
    return true;
}

// Коэффициент восстановления для удара со скоростью speed.
// Медленные касания (до 60 px/с) считаем неупругими — иначе тела дрожат на месте.
// По полу и платформам отскок ограничен 0.3, иначе предметы прыгают бесконечно.
float bounce(float speed, float restitution, bool horizontal) {
    if (speed <= 60.f) return 0.f;
    return horizontal ? std::min(restitution, 0.3f) : restitution;
}

// Пересечение отрезка [p, p + d] с полосой [lo, hi].
// Даёт интервал времени [tIn, tOut], внутри которого точка находится в полосе.
// Это половина слэб-теста: так ищется момент входа тела в стенку по одной оси.
bool slabInterval(float p, float d, float lo, float hi, float& tIn, float& tOut) {
    if (std::fabs(d) < 1e-6f) return p >= lo && p <= hi;  // движемся параллельно полосе
    float t1 = (lo - p) / d;
    float t2 = (hi - p) / d;
    if (t1 > t2) std::swap(t1, t2);
    tIn = std::max(tIn, t1);
    tOut = std::min(tOut, t2);
    return tIn <= tOut;
}

// CCD для AABB: за какое время t ∈ [0, dt] движущееся тело коснётся цели.
// Идея (сумма Минковского): увеличиваем цель на размер тела и пускаем по ней
// левый верхний угол. Для каждой оси считаем интервалы входа и выхода:
//   вход — максимум входов по X и Y, выход — минимум выходов.
// Если вход позже выхода, тела разминулись. Время входа и ось входа дают
// момент контакта и нормаль. Возвращает -1, если контакта нет.
float sweepBox(const Body& b, const sf::FloatRect& target, const sf::Vector2f& targetVel, float dt,
               sf::Vector2f& normal) {
    const float dx = (b.vel.x - targetVel.x) * dt;
    const float dy = (b.vel.y - targetVel.y) * dt;

    // Цель расширяем на размер тела — дальше движется точка (левый верхний угол).
    float inX = -1e9f;
    float outX = 1e9f;
    float inY = -1e9f;
    float outY = 1e9f;

    if (!slabInterval(b.box.left, dx, target.left - b.box.width, target.left + target.width, inX, outX))
        return -1.f;
    if (!slabInterval(b.box.top, dy, target.top - b.box.height, target.top + target.height, inY, outY))
        return -1.f;

    const float tEnter = std::max(inX, inY);
    if (tEnter < 0.f || tEnter > 1.f) return -1.f;

    normal = (inX > inY) ? sf::Vector2f{dx > 0.f ? 1.f : -1.f, 0.f}
                         : sf::Vector2f{0.f, dy > 0.f ? 1.f : -1.f};

    if (b.vel.x * normal.x + b.vel.y * normal.y <= 0.f) return -1.f;  // уже расходимся
    return tEnter * dt;
}

// Выталкивание из неподвижной стенки + отражение скорости.
// Ось выбираем по форме опоры, а не по минимальному перекрытию:
// у пола перекрытие по X огромное, но выталкивать надо вверх.
// Направление — по знаку скорости: тело возвращается туда, откуда пришло.
void resolveStatic(Body& b, const sf::FloatRect& wall) {
    const float ox = std::min(b.box.left + b.box.width, wall.left + wall.width) -
                     std::max(b.box.left, wall.left);
    const float oy = std::min(b.box.top + b.box.height, wall.top + wall.height) -
                     std::max(b.box.top, wall.top);
    if (ox <= 0.f || oy <= 0.f) return;

    if (wall.width > wall.height) {  // горизонтальная опора: пол, платформа
        const float sign = b.vel.y >= 0.f ? 1.f : -1.f;
        b.box.top -= sign * oy;

        const float vn = b.vel.y * sign;  // скорость сближения со стенкой
        if (vn > 0.f) b.vel.y -= (1.f + bounce(vn, b.restitution(), true)) * vn * sign;
        b.vel.x *= 0.95f;  // трение: без него тела скользят по полу вечно
    } else {  // вертикальная стена: боковые границы и тонкая стенка
        const float sign = b.vel.x >= 0.f ? 1.f : -1.f;
        b.box.left -= sign * ox;

        const float vn = b.vel.x * sign;
        if (vn > 0.f) {
            b.vel.x -= (1.f + bounce(vn, b.restitution(), false)) * vn * sign;
            if (b.fast) b.bounced = true;
        }
    }
}

// Контакт двух тел.
// 1) Раздвигаем пропорционально обратным массам: лёгкий снаряд сдвигается сильнее.
// 2) Меняем импульс: j = (1 + e)·vₙ / (1/m₁ + 1/m₂), где vₙ — скорость сближения.
// Раздвижение ограничено 8 px за проход, иначе пара проталкивает тело сквозь стенку.
void resolvePair(Body& a, Body& b) {
    sf::Vector2f n;
    float depth = 0.f;
    if (!overlap(a.box, b.box, n, depth)) return;

    const float total = a.invMass() + b.invMass();
    const float push = std::min(depth, 8.f);
    const float shareA = push * (a.invMass() / total);
    const float shareB = push * (b.invMass() / total);

    a.box.left -= n.x * shareA;
    a.box.top -= n.y * shareA;
    b.box.left += n.x * shareB;
    b.box.top += n.y * shareB;

    const float vn = (a.vel.x - b.vel.x) * n.x + (a.vel.y - b.vel.y) * n.y;
    if (vn > 0.f) {
        const float j = (1.f + bounce(vn, 0.5f, false)) * vn / total;
        a.vel -= n * (j * a.invMass());
        b.vel += n * (j * b.invMass());
    }
}

// Удар снаряда по обычному телу.
// Раздвигаем только по X и меняем только горизонтальную скорость:
// снаряд должен остаться в своей «дорожке», а не нырять в кучу блоков.
// Импульс по X передаётся обычному телу — он получает толчок и падает.
void resolveFastNormal(Body& bullet, Body& box, int& hitCounter) {
    const float ox = std::min(bullet.box.left + bullet.box.width, box.box.left + box.box.width) -
                     std::max(bullet.box.left, box.box.left);
    const float oy = std::min(bullet.box.top + bullet.box.height, box.box.top + box.box.height) -
                     std::max(bullet.box.top, box.box.top);
    if (ox <= 0.f || oy <= 0.f) return;

    const float total = bullet.invMass() + box.invMass();
    const float sign = bullet.vel.x >= 0.f ? 1.f : -1.f;
    const float push = std::min(ox, 8.f) * 0.5f;

    bullet.box.left -= sign * push * (bullet.invMass() / total);
    box.box.left += sign * push * (box.invMass() / total);

    const float vn = (bullet.vel.x - box.vel.x) * sign;
    if (vn > 0.f) {
        const float j = (1.f + bounce(vn, 0.5f, false)) * vn / total;
        bullet.vel.x -= j * bullet.invMass() * sign;
        box.vel.x += j * box.invMass() * sign;
        ++hitCounter;
    }
}

// Несколько проходов разрешения контактов.
// Сначала пары тел, в конце — стенки: если выталкивать из стенки раньше,
// следующая пара снова затолкает тело внутрь. Четырёх проходов хватает,
// чтобы стек и куча блоков не «дрожали».
void resolveOverlaps(std::vector<Body>& group, const std::vector<sf::FloatRect>& walls, World& world,
                     std::vector<Body>* others = nullptr) {
    for (int pass = 0; pass < 4; ++pass) {
        if (others) {
            for (Body& a : group)
                for (Body& b : *others) resolveFastNormal(a, b, world.fastNormalHits);
        }

        for (size_t i = 0; i < group.size(); ++i)
            for (size_t j = i + 1; j < group.size(); ++j) resolvePair(group[i], group[j]);

        for (Body& b : group)
            for (const sf::FloatRect& w : walls) resolveStatic(b, w);
    }
}

// Полунеявный Эйлер: сначала обновляем скорость (гравитация), затем позицию.
// prevPos запоминаем до движения — по нему рисуем с интерполяцией.
void integrate(std::vector<Body>& group, const std::vector<sf::FloatRect>& walls, float dt,
               World& world, std::vector<Body>* others = nullptr) {
    for (Body& b : group) {
        b.prevPos = {b.box.left, b.box.top};
        b.vel.y += GRAVITY * dt;
        b.box.left += b.vel.x * dt;
        b.box.top += b.vel.y * dt;
    }
    resolveOverlaps(group, walls, world, others);
}

// ------------------------------- CCD --------------------------------------

// Результат поиска столкновения: время, нормаль и с кем именно.
struct Hit {
    float time = -1.f;
    sf::Vector2f normal;
    Body* body = nullptr;
};

// Проверить одну цель и запомнить её, если она ближе всех найденных.
void considerHit(const Body& b, const sf::FloatRect& rect, Body* body, float dt, Hit& best) {
    sf::Vector2f n;
    const float t = sweepBox(b, rect, {0.f, 0.f}, dt, n);
    if (t < 0.f) return;
    if (best.time >= 0.f && t >= best.time) return;
    best.time = t;
    best.normal = n;
    best.body = body;
}

// Самое раннее столкновение снаряда: стенки, обычные тела, другие снаряды.
// Цели считаем неподвижными на время поиска — шаг короткий, ошибка мала.
Hit findHit(const Body& b, World& w, float dt) {
    Hit best;
    for (const sf::FloatRect& wall : w.walls) considerHit(b, wall, nullptr, dt, best);
    for (Body& o : w.normal) considerHit(b, o.box, &o, dt, best);
    for (Body& o : w.fast) {
        if (&o != &b) considerHit(b, o.box, &o, dt, best);
    }
    return best;
}

// CCD-шаг: движемся от контакта к контакту.
// Нашли ближайший момент столкновения → перенесли тело туда → применили импульс →
// посчитали остаток времени и повторили. Если контактов больше нет, остаток шага
// просто интегрируется. Так быстрый снаряд не может «перепрыгнуть» стенку.
void stepCCD(Body& b, World& world, float dt) {
    b.prevPos = {b.box.left, b.box.top};
    b.vel.y += GRAVITY * dt;

    float left = dt;
    for (int iter = 0; iter < 8 && left > 1e-4f; ++iter) {
        const Hit hit = findHit(b, world, left);
        if (hit.time < 0.f) {
            b.box.left += b.vel.x * left;
            b.box.top += b.vel.y * left;
            return;
        }

        b.box.left += b.vel.x * hit.time;
        b.box.top += b.vel.y * hit.time;
        b.box.left -= hit.normal.x * 0.01f;  // чуть отодвинуться от поверхности
        b.box.top -= hit.normal.y * 0.01f;

        const sf::Vector2f otherVel = hit.body ? hit.body->vel : sf::Vector2f{0.f, 0.f};
        const float total = b.invMass() + (hit.body ? hit.body->invMass() : 0.f);
        const float vn = (b.vel.x - otherVel.x) * hit.normal.x + (b.vel.y - otherVel.y) * hit.normal.y;
        if (vn > 0.f) {
            const float e = bounce(vn, b.restitution(), std::fabs(hit.normal.y) > 0.5f);
            const float j = (1.f + e) * vn / total;
            b.vel -= hit.normal * (j * b.invMass());
            if (!hit.body && std::fabs(hit.normal.x) > 0.5f) b.bounced = true;
            if (hit.body) {
                hit.body->vel += hit.normal * (j * hit.body->invMass());
                if (!hit.body->fast) ++world.fastNormalHits;
            }
        }

        left -= hit.time;
    }

    if (left > 0.f) {  // исчерпали итерации — доинтегрируем остаток
        b.box.left += b.vel.x * left;
        b.box.top += b.vel.y * left;
    }
}

// ------------------------------- сцены ------------------------------------

Body makeBody(float x, float y, float w, float h, bool fast) {
    Body b;
    b.box = {x, y, w, h};
    b.prevPos = {x, y};
    b.fast = fast;
    return b;
}

void addStatic(World& world, float x, float y, float w, float h) {
    world.walls.push_back({x, y, w, h});
}

void addNormal(World& world, float x, float y, float w, float h, float vx, float vy) {
    Body b = makeBody(x, y, w, h, false);
    b.vel = {vx, vy};
    world.normal.push_back(b);
}

void addBullet(World& world, float x, float y, float vx) {
    Body b = makeBody(x, y, BULLET_SIZE, BULLET_SIZE, true);
    b.vel = {vx, 0.f};
    world.fast.push_back(b);
}

}  // namespace

void World::load(Scene s) {
    scene = s;
    tunnelings = 0;
    fastNormalHits = 0;
    walls.clear();
    normal.clear();
    fast.clear();
    startPos.clear();

    // Общая геометрия: пол и боковые границы, чтобы тела не улетали за экран.
    addStatic(*this, 0.f, FLOOR_Y, WIDTH, 30.f);
    addStatic(*this, 0.f, WALL_TOP, 24.f, FLOOR_Y - WALL_TOP);
    addStatic(*this, WIDTH - 24.f, WALL_TOP, 24.f, FLOOR_Y - WALL_TOP);

    if (s == Scene::Wall) {
        // Снаряд 2000 px/с и стенка 10 px: на 60 Гц снаряд проскакивает,
        // в CCD и на 240 Гц — сталкивается.
        addStatic(*this, WALL_X, WALL_TOP, WALL_W, FLOOR_Y - WALL_TOP);
        addBullet(*this, 80.f, 280.f, BULLET_SPEED);
    } else if (s == Scene::Pair) {
        // Быстрый снаряд бьёт обычное тело: оба получают импульс.
        addNormal(*this, 620.f, 280.f, 50.f, 50.f, 0.f, 0.f);
        addBullet(*this, 80.f, 300.f, 1500.f);
    } else if (s == Scene::Columns) {
        // Четыре опоры и по три блока над каждой; блоки стартуют выше и падают.
        for (int i = 0; i < 4; ++i) {
            const float x = 280.f + 160.f * static_cast<float>(i);
            addStatic(*this, x, FLOOR_Y - 28.f, 100.f, 28.f);
            for (int j = 0; j < 3; ++j) {
                const float gap = 130.f + 30.f * static_cast<float>(j);
                addNormal(*this, x + 30.f, FLOOR_Y - 28.f - 40.f * static_cast<float>(j + 1) - gap,
                          40.f, 40.f, 0.f, 0.f);
            }
        }
    } else if (s == Scene::Stack) {
        // Стек 3 × 5 кубов на широкой опоре и снаряд в нижний ряд.
        addStatic(*this, 490.f, FLOOR_Y - 28.f, 220.f, 28.f);
        for (int col = 0; col < 3; ++col)
            for (int row = 0; row < 5; ++row)
                addNormal(*this, 500.f + 40.f * static_cast<float>(col),
                          FLOOR_Y - 28.f - 36.f * static_cast<float>(row + 1), 36.f, 36.f, 0.f, 0.f);
        addBullet(*this, 60.f, FLOOR_Y - 70.f, 1800.f);
    } else if (s == Scene::TwoNormal) {
        // Два обычных тела летят навстречу друг другу.
        addNormal(*this, 120.f, 140.f, 44.f, 44.f, 800.f, 0.f);
        addNormal(*this, WIDTH - 164.f, 140.f, 44.f, 44.f, -800.f, 0.f);
    } else if (s == Scene::TwoFast) {
        // Два снаряда летят навстречу: на 60 Гц могут разминуться.
        addBullet(*this, 90.f, 300.f, BULLET_SPEED);
        addBullet(*this, WIDTH - 106.f, 300.f, -BULLET_SPEED);
    }

    for (const Body& b : normal) startPos.push_back({b.box.left, b.box.top});
}

// Тик мира.
// Discrete: один шаг 1/60 — всё проверяется в конце шага, поэтому быстрый
//           снаряд успевает перепрыгнуть тонкую стенку.
// MultiRate: обычные тела шагают раз в тик, снаряды — 4 раза по 1/240;
//           за подшаг снаряд проходит в 4 раза меньше и стенку не пропускает.
// CCD: обычные тела как в discrete, снаряды — через sweepBox (точный момент контакта).
void World::step(float dt) {
    if (mode == Mode::MultiRate) {
        integrate(normal, walls, dt, *this);
        for (int i = 0; i < SUBSTEPS; ++i) integrate(fast, walls, dt / SUBSTEPS, *this, &normal);
    } else if (mode == Mode::CCD) {
        integrate(normal, walls, dt, *this);
        for (Body& b : fast) stepCCD(b, *this, dt);
        resolveOverlaps(fast, walls, *this, &normal);
    } else {
        integrate(normal, walls, dt, *this);
        integrate(fast, walls, dt, *this, &normal);
    }

    // Туннелирование: центр снаряда сменил сторону тонкой стенки за один тик.
    if (scene == Scene::Wall) {
        for (const Body& b : fast) {
            const float cx = b.box.left + b.box.width * 0.5f;
            const float px = b.prevPos.x + b.box.width * 0.5f;
            if ((px < WALL_X) != (cx < WALL_X)) ++tunnelings;
        }
    }
}
