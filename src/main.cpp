#include <SFML/Graphics.hpp>

#include <algorithm>

// Пробный проект: окно и падающий квадрат.
int main() {
    sf::RenderWindow window(sf::VideoMode(1200, 720), "LR3");
    window.setVerticalSyncEnabled(true);

    sf::RectangleShape box({14.f, 14.f});
    box.setFillColor(sf::Color(224, 64, 192));

    float y = 280.f;
    float vy = 0.f;
    sf::Clock clock;

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
        }

        const float dt = std::min(clock.restart().asSeconds(), 0.1f);
        vy += 900.f * dt;
        y += vy * dt;
        if (y > 600.f) {
            y = 600.f;
            vy = -vy * 0.5f;
        }

        window.clear(sf::Color(23, 18, 31));
        box.setPosition(80.f, y);
        window.draw(box);
        window.display();
    }
    return 0;
}
