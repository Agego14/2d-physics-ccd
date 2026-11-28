#include "ui.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

#include "config.h"

namespace {

const sf::Color COL_BG(23, 18, 31);
const sf::Color COL_LINE(52, 45, 63);
const sf::Color COL_TEXT(206, 201, 216);
const sf::Color COL_DIM(132, 127, 146);
const sf::Color COL_CYAN(85, 200, 240);
const sf::Color COL_MAGENTA(224, 64, 192);
const sf::Color COL_PURPLE(139, 107, 217);
const sf::Color COL_FLOOR(207, 211, 221);
const sf::Color COL_RED(232, 96, 96);
const sf::Color COL_GREEN(90, 200, 120);

struct Status {
    std::string text;
    sf::Color color;
};

const char* modeName(Mode m) {
    switch (m) {
        case Mode::Discrete: return "60 Гц";
        case Mode::MultiRate: return "MULTI 60/240";
        case Mode::CCD: return "CCD";
    }
    return "";
}

const char* sceneTitle(Scene s) {
    switch (s) {
        case Scene::Wall: return "Снаряд 2000 px/с — стенка 10 px";
        case Scene::Pair: return "Быстрый и обычный — столкновение и падение";
        case Scene::Columns: return "Столбики и падающие тела";
        case Scene::Stack: return "Стек из 15 кубов";
        case Scene::TwoNormal: return "Два обычных тела";
        case Scene::TwoFast: return "Два быстрых тела";
    }
    return "";
}

float maxSpeed(const std::vector<Body>& bodies) {
    float v = 0.f;
    for (const Body& b : bodies) v = std::max(v, std::sqrt(b.vel.x * b.vel.x + b.vel.y * b.vel.y));
    return v;
}

bool allLanded(const World& w) {
    if (w.normal.empty() && w.fast.empty()) return false;
    for (const Body& b : w.normal)
        if (b.box.top + b.box.height < FLOOR_Y - 2.f) return false;
    for (const Body& b : w.fast)
        if (b.box.top + b.box.height < FLOOR_Y - 2.f) return false;
    return true;
}

bool stackBroken(const World& w) {
    for (size_t i = 0; i < w.normal.size() && i < w.startPos.size(); ++i) {
        if (std::fabs(w.normal[i].box.left - w.startPos[i].x) > 50.f) return true;
        if (std::fabs(w.normal[i].box.top - w.startPos[i].y) > 120.f) return true;
    }
    return false;
}

// Короткий вывод о том, что произошло в сцене: туннелирование, удар,
// устойчивый стек, приземление и т.п.
Status sceneStatus(const World& w) {
    switch (w.scene) {
        case Scene::Wall: {
            if (w.tunnelings > 0) return {"ТУННЕЛИРОВАНИЕ: снаряд прошёл стену", COL_RED};
            for (const Body& b : w.fast)
                if (b.bounced) return {"СТОЛКНОВЕНИЕ: снаряд отскочил от стены", COL_GREEN};
            return {"Снаряд летит к стене…", COL_DIM};
        }
        case Scene::Pair:
            if (w.fastNormalHits > 0)
                return {"УДАР ПОДТВЕРЖДЁН: оба тела получили импульс и падают", COL_GREEN};
            return {"Снаряд летит к обычному телу…", COL_DIM};
        case Scene::Columns:
            if (maxSpeed(w.normal) < 20.f)
                return {"СИСТЕМА УСПОКОИЛАСЬ: блоки стоят на опорах", COL_GREEN};
            return {"Блоки падают и оседают на опорах…", COL_DIM};
        case Scene::Stack:
            if (stackBroken(w)) return {"СТЕК РАЗРУШЕН: блоки разлетелись", COL_RED};
            if (w.fastNormalHits > 0) return {"СТЕК УСТОЯЛ: блоки остались на опоре", COL_GREEN};
            return {"Кубы оседают на опоре…", COL_DIM};
        case Scene::TwoNormal:
        case Scene::TwoFast:
            if (allLanded(w))
                return {"ОБА ДИНАМИЧЕСКИХ ТЕЛА СТОЛКНУЛИСЬ И ПРИЗЕМЛИЛИСЬ", COL_GREEN};
            return {"Два тела сближаются…", COL_DIM};
    }
    return {"", COL_DIM};
}

void drawText(sf::RenderWindow& window, const sf::Font& font, const std::string& s, unsigned size,
              float x, float y, const sf::Color& color) {
    sf::Text text(sf::String::fromUtf8(s.begin(), s.end()), font, size);
    text.setPosition(x, y);
    text.setFillColor(color);
    window.draw(text);
}

sf::Vector2f renderPos(const Body& b, float alpha) {
    return {b.prevPos.x + (b.box.left - b.prevPos.x) * alpha,
            b.prevPos.y + (b.box.top - b.prevPos.y) * alpha};
}

}

void drawWorld(sf::RenderWindow& window, const World& world, float alpha) {
    for (size_t i = 0; i < world.walls.size(); ++i) {
        const sf::FloatRect& w = world.walls[i];
        if (i == 0) {
            sf::RectangleShape line({WIDTH - 32.f, 2.f});
            line.setPosition(16.f, FLOOR_Y);
            line.setFillColor(COL_FLOOR);
            window.draw(line);
            continue;
        }
        sf::RectangleShape shape({w.width, w.height});
        shape.setPosition(w.left, w.top);
        shape.setFillColor(COL_PURPLE);
        window.draw(shape);
    }

    for (const Body& b : world.normal) {
        sf::RectangleShape shape({b.box.width, b.box.height});
        shape.setPosition(renderPos(b, alpha));
        shape.setFillColor(COL_CYAN);
        window.draw(shape);
    }

    for (const Body& b : world.fast) {
        sf::RectangleShape shape({b.box.width, b.box.height});
        shape.setPosition(renderPos(b, alpha));
        shape.setFillColor(COL_MAGENTA);
        window.draw(shape);
    }
}

// Заголовок сцены, бейдж режима, строка статуса и замеры.
void drawUi(sf::RenderWindow& window, const sf::Font& font, const World& world, float physicsMs,
            float fastPerFrame, bool paused) {
    std::ostringstream title;
    title << static_cast<int>(world.scene) << " · " << sceneTitle(world.scene);
    drawText(window, font, title.str(), 17, 20.f, 14.f, COL_TEXT);

    const sf::Color modeColor = world.mode == Mode::Discrete  ? COL_RED
                                : world.mode == Mode::CCD     ? COL_GREEN
                                                              : sf::Color(255, 184, 84);
    const std::string badge = modeName(world.mode);
    sf::Text badgeText(sf::String::fromUtf8(badge.begin(), badge.end()), font, 15);
    badgeText.setPosition(WIDTH - 20.f - badgeText.getLocalBounds().width, 16.f);
    badgeText.setFillColor(modeColor);
    window.draw(badgeText);

    sf::RectangleShape divider({WIDTH - 40.f, 1.f});
    divider.setPosition(20.f, PANEL_Y);
    divider.setFillColor(COL_LINE);
    window.draw(divider);

    const Status status = sceneStatus(world);
    drawText(window, font, status.text, 16, 20.f, 638.f, status.color);

    std::ostringstream stats;
    stats << std::fixed << std::setprecision(3) << physicsMs << " мс/кадр"
          << "   ·   240 Гц/кадр: " << std::setprecision(1) << fastPerFrame;
    drawText(window, font, stats.str(), 13, 20.f, 666.f, COL_DIM);

    drawText(window, font, "1–2 — режим   ·   4–9 — сцена   ·   R — сброс   ·   Space — пауза",
             13, 20.f, 694.f, COL_DIM);

    if (paused) drawText(window, font, "ПАУЗА", 13, WIDTH - 80.f, 638.f, COL_RED);
}

void clearBackground(sf::RenderWindow& window) {
    window.clear(COL_BG);
}
