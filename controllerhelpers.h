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

void clamp_to_max_length(vec2& vector, float max)
{
    float length_squared = vector.length_squared();
    if(length_squared > max * max)
    {
        vector /= sqrtf(length_squared);
        vector *= max;
    }
}

void spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& a, 
    vec2 max_v, 
    float halflife, 
    float dt)
{
    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = v - max_v;
    vec2 j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + max_v * dt + x;
    v = eydt*(j0 + j1*dt) + max_v;
    a = eydt*(a - j1*y*dt);
}

void velocity_spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& vi, 
    vec2& a, 
    vec2 max_v, 
    float halflife, 
    float max_accel,
    float dt)
{
    vec2 v_diff = max_v - vi;
    float v_diff_length = v_diff.length();
    vec2 v_diff_dir = v_diff_length > 0.0001f ? v_diff / v_diff_length : vec2(0.0f);

    float t_goal_future = halflife_to_lag(halflife);
	vec2 max_v_future = v_diff_length > t_goal_future * max_accel ? vi + (v_diff_dir * max_accel) * t_goal_future : max_v;

    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = v - max_v_future;
    vec2 j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + max_v_future * dt + x;
    v = eydt*(j0 + j1*dt) + max_v_future;
    a = eydt*(a - j1*y*dt);
    vi = v_diff_length > dt * max_accel ? vi + v_diff_dir * max_accel * dt : max_v;
}

void simple_spring_damper_exact(
    vec2& x, 
    vec2& v, 
    vec2 x_goal, 
    float halflife, 
    float dt)
{
    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = x - x_goal;
    vec2 j1 = v + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(j0 + j1*dt) + x_goal;
    v = eydt*(v - j1*y*dt);
}

void velocity_spring_damper_exact(
    vec2& x,
    vec2& v,
    vec2& xi,
    vec2 x_goal,
    float max_v,
    float halflife,
    float dt,
    float eps = 1e-5f)
{
    vec2 x_diff = x_goal - xi;
    float x_diff_length = x_diff.length();
    vec2 x_diff_dir = x_diff_length > FLT_EPSILON ? x_diff / x_diff_length : vec2(0.0f);
    
    float t_goal_future = halflife_to_lag(halflife);
    vec2 x_goal_future = x_diff_length > t_goal_future * max_v ? xi + (x_diff_dir * max_v) * t_goal_future : x_goal;
    
    simple_spring_damper_exact(x, v, x_goal_future, halflife, dt);
    
    xi = x_diff_length > dt * max_v ? xi + x_diff_dir * max_v * dt : x_goal;
}

void clamp_position(vec2& position, vec2& velocity, const vec2& min, const vec2& max)
{
    if(position.x < min.x)
    {
        position.x = min.x;
        velocity.x = ::max(0.0f, velocity.x);
    }
    else if(position.x > max.x)
    {
        position.x = max.x;
        velocity.x = ::min(0.0f, velocity.x);
    }

    if(position.y < min.y)
    {
        position.y = min.y;
        velocity.y = ::max(0.0f, velocity.y);
    }
    else if(position.y > max.y)
    {
        position.y = max.y;
        velocity.y = ::min(0.0f, velocity.y);
    }
}
