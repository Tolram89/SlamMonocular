#include <iostream>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include "../include/FrameData.hpp"
#include "../include/MapWindow.hpp"

int main() {
    try
    {
        MapWindow mapWindow("mapwindow", 500, 500);
        std::vector<cv::Point3f> pts;

        // 1. Grille au sol (Y = +1.0m, X de -2m à +2m, Z de 1m à 5m)
        for (float x = -2.0f; x <= 2.0f; x += 0.25f) {
            for (float z = 1.0f; z <= 5.0f; z += 0.25f) {
                pts.emplace_back(x, 1.0f, z);
            }
        }

        // 2. Mur du fond (Z = 5.0m, Y de -1.5m à +1.0m)
        for (float x = -2.0f; x <= 2.0f; x += 0.25f) {
            for (float y = -1.5f; y <= 1.0f; y += 0.25f) {
                pts.emplace_back(x, y, 5.0f);
            }
        }

        // 3. Murs gauche (X = -2.0m) et droit (X = +2.0m)
        for (float z = 1.0f; z <= 5.0f; z += 0.25f) {
            for (float y = -1.5f; y <= 1.0f; y += 0.25f) {
                pts.emplace_back(-2.0f, y, z);
                pts.emplace_back(2.0f, y, z);
            }
        }

        // 4. Une "table" au centre (plateau à Y = +0.3m, Z de 2.5m à 3.5m)
        for (float x = -0.6f; x <= 0.6f; x += 0.1f) {
            for (float z = 2.5f; z <= 3.5f; z += 0.1f) {
                pts.emplace_back(x, 0.3f, z);
            }
        }
        // 4 pieds de la table (de Y = 0.3m jusqu'au sol Y = 1.0m)
        for (float y = 0.3f; y <= 1.0f; y += 0.1f) {
            pts.emplace_back(-0.6f, y, 2.5f);
            pts.emplace_back(0.6f, y, 2.5f);
            pts.emplace_back(-0.6f, y, 3.5f);
            pts.emplace_back(0.6f, y, 3.5f);
        }

        // 5. Repère asymétrique à l'origine (0, 0, 2.0) pour vérifier les axes X, Y, Z
        for (int i = 1; i <= 5; ++i) {
            pts.emplace_back(i * 0.1f, 0.0f, 2.0f); // Branche X+ (vers la droite)
            pts.emplace_back(0.0f, i * 0.1f, 2.0f); // Branche Y+ (vers le bas)
            pts.emplace_back(0.0f, 0.0f, 2.0f + i * 0.1f); // Branche Z+ (vers le fond)
        }

        while (!glfwWindowShouldClose(mapWindow.getWindow()))
        {
            mapWindow.render(pts, glm::vec3(1.0f, 1.0f, -1.0f));
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
    }

    return 0;
}
