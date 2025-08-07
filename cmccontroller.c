#include "common.h"
#include "vec2.h"
#include "controllerhelpers.h"

//--------------------------------------

enum
{
    TRAJ_MAX = 32,
    TRAJ_SUB = 4,
    PRED_MAX = 4,
    PRED_SUB = 4,
};

vec2 traj_prev[TRAJ_MAX];

enum
{
    HISTORY_MAX = 256
};

float v_length_prev[HISTORY_MAX];
float vi_length_prev[HISTORY_MAX];
float v_goal_prev[HISTORY_MAX];
float t_prev[HISTORY_MAX];
bool is_accel_prev[HISTORY_MAX];

 int GuiValueBoxFloat(Rectangle bounds, const char *text, float *value, bool editMode)
 {
    char textValue[RAYGUI_VALUEBOX_MAX_CHARS + 1] = "\0";
    sprintf(textValue, "%2.2f", *value);
    return GuiValueBoxFloat(bounds, text, textValue, value, editMode);
 }

int main(void)
{
    // Init Window
    
    const int screenWidth = 640 * 2;
    const int screenHeight = 360 * 2;

    InitWindow(screenWidth, screenHeight, "raylib [springs] example - cmc velocity controller");

    // Init Variables

    float halflife = 0.1f;
    float friction = 10.0f;
    float max_accel = 700.0f;
    float max_decel = 2400.0f;
    float dt = 1.0 / 60.0f;
    float timescale = screenWidth / (HISTORY_MAX * dt);
    float velscale = 1.0f;
    float goalOffset = screenWidth;
    float walk_speed_mult = 0.5f;
    float max_speed = 250.0f;
    float t = 0.0;
    bool show_speed = true;
    bool show_intermediate_speed = false;
    bool show_goal_speed = false;
    bool is_walking = false;
    
    SetTargetFPS(1.0f / dt);

    // Trajectory
    vec2 position(screenWidth / 2.0f, screenHeight / 2.0f);    
    vec2 velocity(0.0f, 0.0f);

    // Turning / friction spring
    vec2 turning_spring_a(0.0f, 0.0f);

    // speed spring vars
    vec2 velocity_spring_vi (0.0f, 0.0f);
    vec2 velocity_spring_a (0.0f, 0.0f);

    vec2 goal_dir(0.0f, 0.0f);

    vec2 velocity_goal(0.0f, 0.0f);
    
    for (int i = 0; i < TRAJ_MAX; i++)
    {
        traj_prev[i] = vec2(screenWidth / 2.0f, screenHeight / 2.0f);
    }
        
    for (int i = 0; i < HISTORY_MAX; i++)
    {
        v_length_prev[i] = 0.0f;
        vi_length_prev[i] = 0.0f;
        t_prev[i] = 0.0f;
        is_accel_prev[i] = false;
        v_goal_prev[i] = 0.0f;
    }
    
    while (!WindowShouldClose())
    {
        // Shift History
        
        for (int i = TRAJ_MAX - 1; i > 0; i--)
        {
            traj_prev[i] = traj_prev[i - 1];
        }

        for (int i = HISTORY_MAX -1; i > 0; i--)
        {
            v_length_prev[i] = v_length_prev[i - 1];
            vi_length_prev[i] = vi_length_prev[i - 1];
            t_prev[i] = t_prev[i - 1];
            is_accel_prev[i] = is_accel_prev[i-1];
            v_goal_prev[i] = v_goal_prev[i-1];
        }
        
        // Controller
        float guiElementHeight = 20.0f;
        float guiY = 20.0f;
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "halflife", TextFormat("%5.3f", halflife), &halflife, 0.0f, 0.5f); guiY += guiElementHeight;
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "friction", TextFormat("%5.3f", friction), &friction, 0.0f, 25.0f); guiY += guiElementHeight;
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "max accel", TextFormat("%5.3f", max_accel), &max_accel, 0.0f, 5000.0f); guiY += guiElementHeight;
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "max decel", TextFormat("%5.3f", max_decel), &max_decel, 0.0f, 5000.0f); guiY += guiElementHeight;
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "max speed", TextFormat("%5.3f", max_speed), &max_speed, 0.0f, 500.0f); guiY += guiElementHeight;
        float speed = (traj_prev[1] - traj_prev[2]).length() / dt;
        GuiProgressBar((Rectangle){ 100, guiY, 240, 20 }, "current speed", TextFormat("%5.3f", speed), &speed, 0.0f, max_speed); guiY += guiElementHeight;
        GuiCheckBox((Rectangle){ 100, guiY, 20, 20 }, "show speed", &show_speed); guiY += guiElementHeight;
        GuiCheckBox((Rectangle){ 100, guiY, 20, 20 }, "show intermediate speed", &show_intermediate_speed); guiY += guiElementHeight;
        GuiCheckBox((Rectangle){ 100, guiY, 20, 20 }, "show goal speed", &show_goal_speed); guiY += guiElementHeight;
        GuiCheckBox((Rectangle){ 100, guiY, 20, 20 }, "is walking", &is_walking); guiY += guiElementHeight;

        // Update Spring

        is_walking = IsKeyDown(KEY_LEFT_SHIFT) || IsGamepadButtonDown(0, GAMEPAD_BUTTON_LEFT_TRIGGER_1);
        
        vec2 input;
        get_controller_inputs(input);
       
        velocity_goal = max_speed * input;
        if(is_walking)
        {
            velocity_goal *= walk_speed_mult;
        }

        bool is_accel = (1.1f * velocity_goal.length_squared()) > velocity.length_squared();

        t += dt;

        float accel = is_accel ? max_accel : max_decel;

        // speed spring (velocity)
        float v_goal_squared_length = velocity_goal.length_squared();

        // rotate vi towards target
        
        if(v_goal_squared_length > FLT_EPSILON)
        {
            float vi_length = velocity_spring_vi.length();
            velocity_spring_vi = velocity_goal / sqrtf(v_goal_squared_length);
            velocity_spring_vi *= vi_length;
        }

        vec2 prev_vel = velocity;
        velocity_spring_damper_exact(velocity, velocity_spring_a, velocity_spring_vi, velocity_goal, accel, halflife, dt);

        // Clamp
        vec2 actual_accel = (velocity - prev_vel) / dt;

        float accel_clamp = accel;
        if(halflife > 0.0f)
        {
            accel_clamp *= 1.2f; // add a small buffer to allow spring to catch up to target
        }

        clamp_to_max_length(actual_accel, accel_clamp);
        velocity = prev_vel + actual_accel * dt;
        clamp_to_max_length(velocity, max_speed);

        // angular spring
        if(v_goal_squared_length > FLT_EPSILON)
        {
            goal_dir = velocity_goal.get_normalized();
        }
        else if(velocity.length_squared() > FLT_EPSILON)
        {
            goal_dir = velocity.get_normalized();
        }
        
        simple_spring_damper_exact(velocity, turning_spring_a, goal_dir * velocity.length(), damping_to_halflife(friction), dt);
        clamp_to_max_length(velocity, max_speed);

        // euler integrate :(
        position += velocity * dt;

        // clamp to screen
        clamp_position(position, velocity, vec2(0), vec2(screenWidth, screenHeight));
        
        traj_prev[0] = position;
        t_prev[0] = t;
        v_length_prev[0] = velocity.length();
        vi_length_prev[0] = velocity_spring_vi.length();
        is_accel_prev[0] = is_accel;
        v_goal_prev[0] = velocity_goal.length();

        BeginDrawing();
        
            ClearBackground(RAYWHITE);
            
            for (int i = 0; i < TRAJ_MAX - TRAJ_SUB; i += TRAJ_SUB)
            {
                Vector2 start = {traj_prev[i + 0].x, traj_prev[i + 0].y};
                Vector2 stop  = {traj_prev[i + TRAJ_SUB].x, traj_prev[i + TRAJ_SUB].y};
                
                DrawLineV(start, stop, BLUE);                
                DrawCircleV(start, 3, BLUE);                
            }
        

            for (int i = 0; i < HISTORY_MAX - 1; i++)
            {
                if(show_speed)
                {
                    Vector2 x_start = {goalOffset - (t - t_prev[i + 0]) * timescale, screenHeight - velscale * v_length_prev[i]};
                    Vector2 x_stop  = {goalOffset - (t - t_prev[i + 1]) * timescale, screenHeight - velscale * v_length_prev[i +1]};
                    DrawLineV(x_start, x_stop, is_accel_prev[i] ? DARKGREEN : MAROON);
                    DrawCircleV(x_start, 2, is_accel_prev[i] ? DARKGREEN : MAROON);
                }
                
                if(show_intermediate_speed)
                {
                    Vector2 x_start = {goalOffset - (t - t_prev[i + 0]) * timescale, screenHeight - velscale * vi_length_prev[i]};
                    Vector2 x_stop = {goalOffset - (t - t_prev[i + 1]) * timescale, screenHeight - velscale * vi_length_prev[i + 1]};

                    DrawLineV(x_start, x_stop, is_accel_prev[i] ? DARKBLUE : DARKPURPLE);
                    DrawCircleV(x_start, 2, is_accel_prev[i] ? DARKBLUE : DARKPURPLE);
                }

                if(show_goal_speed)
                {
                    Vector2 x_start = {goalOffset - (t - t_prev[i + 0]) * timescale, screenHeight - velscale * v_goal_prev[i]};
                    Vector2 x_stop = {goalOffset - (t - t_prev[i + 1]) * timescale, screenHeight - velscale * v_goal_prev[i + 1]};

                    DrawLineV(x_start, x_stop, GRAY);
                    DrawCircleV(x_start, 2, GRAY);
                }
            }
            
            DrawCircleV((Vector2){position.x, position.y}, 4, DARKBLUE);                
            
            Vector2 gamepadPosition = {position.x, position.y};
            Vector2 gamepadStickPosition = {gamepadPosition.x + input.x * 25, gamepadPosition.y + input.y * 25};
            DrawCircleLines(gamepadPosition.x, gamepadPosition.y, 25, DARKPURPLE);
            DrawCircleV(gamepadPosition, 3, DARKPURPLE);                
            DrawCircleV(gamepadStickPosition, 3, DARKPURPLE);                
            DrawLineV(gamepadPosition, gamepadStickPosition, DARKPURPLE);
            
        EndDrawing();
        
    }

    CloseWindow();

    return 0;
}