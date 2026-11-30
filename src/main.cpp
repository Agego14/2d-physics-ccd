// ЛР №3: 2D rigid body — CCD и multi-rate.
// Точка входа: окно, ввод и главный цикл.
//
// Физика идёт фиксированным шагом 1/60: аккумулятор копит время кадра и запускает
// столько тиков, сколько успело накопиться. Поведение не зависит от FPS, а alpha —
// доля незавершённого тика, по ней кадры интерполируются.

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>

#ifdef _WIN32
#include <windows.h>
#endif

#include "config.h"
#include "ui.h"
#include "world.h"

int main() {
#ifdef _WIN32
    SetProcessDPIAware();
#endif

    const std::string title = "LR3: CCD vs multi-rate";
    sf::RenderWindow window(
        sf::VideoMode(static_cast<unsigned>(WIDTH), static_cast<unsigned>(HEIGHT)),
        sf::String::fromUtf8(title.begin(), title.end()));
    window.setVerticalSyncEnabled(true);

    sf::Font font;
    if (!font.loadFromFile("assets/PTSans-Regular.ttf")) {
        std::fprintf(stderr, "assets/PTSans-Regular.ttf not found\n");
        return 1;
    }

    World world;
    world.mode = Mode::Discrete;
    world.load(Scene::Wall);

    sf::Clock frameClock;
    float accumulator = 0.f;
    float physicsMs = 0.f;
    float ticksPerFrame = 1.f;
    bool paused = false;

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type != sf::Event::KeyPressed) continue;

            switch (event.key.code) {
                case sf::Keyboard::Escape: window.close(); break;
                case sf::Keyboard::Num1: world.mode = Mode::Discrete; world.load(world.scene); accumulator = 0.f; break;
                case sf::Keyboard::Num2: world.mode = Mode::MultiRate; world.load(world.scene); accumulator = 0.f; break;
                case sf::Keyboard::Num3: world.mode = Mode::CCD; world.load(world.scene); accumulator = 0.f; break;
                case sf::Keyboard::Num4: world.load(Scene::Wall); accumulator = 0.f; break;
                case sf::Keyboard::Num5: world.load(Scene::Pair); accumulator = 0.f; break;
                case sf::Keyboard::Num6: world.load(Scene::Columns); accumulator = 0.f; break;
                case sf::Keyboard::Num7: world.load(Scene::Stack); accumulator = 0.f; break;
                case sf::Keyboard::Num8: world.load(Scene::TwoNormal); accumulator = 0.f; break;
                case sf::Keyboard::Num9: world.load(Scene::TwoFast); accumulator = 0.f; break;
                case sf::Keyboard::R: world.load(world.scene); accumulator = 0.f; break;
                case sf::Keyboard::Space: paused = !paused; break;
                default: break;
            }
        }

        const float frameTime = frameClock.restart().asSeconds();

        // Копим время кадра и выполняем целые тики физики.
        if (!paused) {
            accumulator += std::min(frameTime, 0.1f);
            const auto start = std::chrono::steady_clock::now();
            int steps = 0;
            while (accumulator >= DT) {
                world.step(DT);
                accumulator -= DT;
                ++steps;
            }
            const auto end = std::chrono::steady_clock::now();
            const float ms = std::chrono::duration<float, std::milli>(end - start).count();
            physicsMs += (ms - physicsMs) * 0.1f;
            ticksPerFrame += (static_cast<float>(steps) - ticksPerFrame) * 0.1f;
        }

        const float alpha = std::clamp(accumulator / DT, 0.f, 1.f);
        const float fastPerFrame =
            world.mode == Mode::MultiRate ? ticksPerFrame * static_cast<float>(SUBSTEPS) : 0.f;

        clearBackground(window);
        drawWorld(window, world, alpha);
        drawUi(window, font, world, physicsMs, fastPerFrame, paused);
        window.display();
    }
    return 0;
}
