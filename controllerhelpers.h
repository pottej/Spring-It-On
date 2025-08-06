#pragma once
#include "common.h"
#include "vec2.h"

void get_gamepad_inputs(float& gamepadx, float& gamepady)
{
    gamepadx = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X);
    gamepady = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y);
    float gamepadmag = sqrtf(gamepadx*gamepadx + gamepady*gamepady);
    
    if (gamepadmag > 0.4f)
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

void spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& a, 
    vec2 v_goal, 
    float halflife, 
    float dt)
{
    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = v - v_goal;
    vec2 j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + v_goal * dt + x;
    v = eydt*(j0 + j1*dt) + v_goal;
    a = eydt*(a - j1*y*dt);
}