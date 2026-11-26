#pragma once

#include <SFML/Graphics.hpp>

#include "world.h"

void clearBackground(sf::RenderWindow& window);
void drawWorld(sf::RenderWindow& window, const World& world, float alpha);
void drawUi(sf::RenderWindow& window, const sf::Font& font, const World& world, float physicsMs,
            float fastPerFrame, bool paused);
