#pragma once
#include "common.h"
#include "vec2.h"

void get_gamepad_inputs(float& gamepadx, float& gamepady)
{
    gamepadx = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X);
    gamepady = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y);
    float gamepadmag = sqrtf(gamepadx*gamepadx + gamepady*gamepady);
    
    if (gamepadmag > 0.2f)
    {
        float gamepaddirx = gamepadx / gamepadmag;
        float gamepaddiry = gamepady / gamepadmag;
        float gamepadclippedmag = gamepadmag > 1.0f ? 1.0f : gamepadmag*gamepadmag;
        gamepadx = gamepaddirx * gamepadclippedmag;
        gamepady = gamepaddiry * gamepadclippedmag;
    }
    else
    {
        gamepadx = 0.0f;
        gamepady = 0.0f;
    }
}

void get_controller_inputs(vec2& controller_input)
{
    controller_input.x = 0.0f;
    controller_input.y = 0.0f;
    if(IsKeyDown(KEY_W))
    {
        controller_input.y -= 1.0f;
    }
    if(IsKeyDown(KEY_S))
    {
        controller_input.y += 1.0f;
    }
    if(IsKeyDown(KEY_D))
    {
        controller_input.x += 1.0f;
    }
    if(IsKeyDown(KEY_A))
    {
        controller_input.x -= 1.0f;
    }

    // Read pad and handle deadzone
    float gamepadx, gamepady;
    get_gamepad_inputs(gamepadx, gamepady);

    controller_input.x += gamepadx;
    controller_input.y += gamepady;  

    // Clamp input to max mag of 1
    float input_length = controller_input.length();
    if(input_length > 1.0f)
    {
        controller_input.normalize();
    }
}
