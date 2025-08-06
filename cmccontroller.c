#include "common.h"
#include "vec2.h"
#include "controllerhelpers.h"

//--------------------------------------

void simple_spring_damper_exact(
    vec2& x, 
    vec2& v, 
    const vec2& x_goal, 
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

void clamp_to_max_length(vec2& vector, float max)
{
    float length_squared = vector.length_squared();
    if(length_squared > max * max)
    {
        vector /= sqrtf(length_squared);
        vector *= max;
    }
}

void velocity_spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& vi, 
    vec2& a, 
    vec2 v_goal, 
    float halflife, 
    float max_accel,
    float dt)
{
    vec2 v_diff = v_goal - vi;
    float v_diff_length = v_diff.length();
    vec2 v_diff_dir = v_diff_length > 0.0001f ? v_diff / v_diff_length : vec2(0.0f);

    float t_goal_future = halflife_to_lag(halflife);
	vec2 v_goal_future = v_diff_length > t_goal_future * max_accel ? vi + (v_diff_dir * max_accel) * t_goal_future : v_goal;

    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = v - v_goal_future;
    vec2 j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + v_goal_future * dt + x;
    v = eydt*(j0 + j1*dt) + v_goal_future;
    a = eydt*(a - j1*y*dt);
    vi = v_diff_length > dt * max_accel ? vi + v_diff_dir * max_accel * dt : v_goal;
}

void cmc_velocity_spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& vi, 
    vec2& a, 
    vec2 v_goal, 
    float speed_smoothing, 
    float friction,
    float max_accel,
    float dt)
{


    #if 0
    // First rotate towards target
    float v_goal_squared_length = v_goal.length_squared();
    if(v_goal_squared_length > FLT_EPSILON)
    {
        float vi_length = vi.length();
        vi = v_goal / sqrtf(v_goal_squared_length);
        vi *= vi_length;
    }
    velocity_spring_character_update(x,v,vi,a,v_goal,halflife, max_accel, dt);
    #else

    // 2 stages:
    // 1) smooth towards desired move dir (using simple spring)
    // 2) smooth towards desired speed (using velocity spring)
    
    float v_goal_squared_length = v_goal.length_squared();
    vec2 v_goal_turn = v_goal.get_normalized() * v.length();
    spring_character_update(x,v,a, v_goal_turn, friction, dt);

    velocity_spring_character_update(x,v,vi,a,v_goal, speed_smoothing, max_accel, dt);

    /*
    // Now ALSO interp towards desired speed
    float desired_speed = v_goal.length();
    float current_speed = v.length();
    //velocity_spring_damper_exact(current_speed, speed_accel, speed_i, speed_smoothing, dt,)

    // todo: use float velocity damper
    float new_speed = damper_exact(current_speed, desired_speed, speed_smoothing, dt);

    // Clamp to max accel
    float speed_diff = new_speed - current_speed;
    if( fabs(speed_diff) > max_accel * dt)
    {
        new_speed = current_speed + (speed_diff > 0.0f ? 1.0f : -1.0f) * max_accel * dt;
    }
    if(v.length() > 0.0f)
    {
        v = new_speed * v.get_normalized();
    }
    else
    {
        v = new_speed * v_goal.get_normalized();
    }
    
    x += v * dt;
    */
    #endif
}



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
    float friction = 1.0f;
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
    vec2 traj(screenWidth / 2.0f, screenHeight / 2.0f);    

    // Turning spring
    vec2 turning_spring_v(0.0f, 0.0f);
    vec2 turning_spring_a(0.0f, 0.0f);

    // speed spring vars
    vec2 speed_spring_v (0.0f, 0.0f);
    vec2 speed_spring_vi (0.0f, 0.0f);
    vec2 speed_spring_a (0.0f, 0.0f);

    vec2 goal_dir(0.0f, 0.0f);

    vec2 traj_v_goal(0.0f, 0.0f);
    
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
        GuiSliderBar((Rectangle){ 100, guiY, 240, 20 }, "friction", TextFormat("%5.3f", friction), &friction, 0.0f, 5.0f); guiY += guiElementHeight;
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
       
        traj_v_goal = max_speed * input;
        if(is_walking)
        {
            traj_v_goal *= walk_speed_mult;
        }

        //bool is_accel = ( (traj_v_goal - trajv) | trajv) >= 0.0001f;
        bool is_accel = (1.1f * traj_v_goal.length_squared()) > speed_spring_v.length_squared();
        //bool is_accel = true;

        t += dt;

        float accel = is_accel ? max_accel : max_decel;


        //cmc_velocity_spring_character_update(traj, trajv, trajvi, traja, traj_v_goal, halflife, friction, accel, dt);



        // Now speed spring (velocity)
        float v_goal_squared_length = traj_v_goal.length_squared();

        // rotate vi towards target
        
        if(v_goal_squared_length > FLT_EPSILON)
        {
            float vi_length = speed_spring_vi.length();
            speed_spring_vi = traj_v_goal / sqrtf(v_goal_squared_length);
            speed_spring_vi *= vi_length;
        }

        vec2 tmp_traj(0);
        vec2 prev_vel = speed_spring_v;
        velocity_spring_character_update(tmp_traj, speed_spring_v, speed_spring_vi, speed_spring_a, traj_v_goal, halflife, accel, dt);

        // Clamp
        vec2 actual_accel = (speed_spring_v - prev_vel) / dt;
        clamp_to_max_length(actual_accel, accel);
        speed_spring_v = prev_vel + actual_accel * dt;
        speed_spring_a = actual_accel;
        clamp_to_max_length(speed_spring_v, max_speed);

        // angular spring
        if(v_goal_squared_length > FLT_EPSILON)
        {
            goal_dir = traj_v_goal.get_normalized();
        }
        else if(turning_spring_v.length_squared() > FLT_EPSILON)
        {
            goal_dir = turning_spring_v.get_normalized();
        }
        
        spring_character_update(tmp_traj, speed_spring_v, speed_spring_a, goal_dir * speed_spring_v.length(), friction, dt);
        clamp_to_max_length(speed_spring_v, max_speed);

        // euler integrate :(
        traj += speed_spring_v * dt;

        // clamp to screen
        traj.clamp(vec2(0,0), vec2(screenWidth, screenHeight));
        
        traj_prev[0] = traj;
        t_prev[0] = t;
        v_length_prev[0] = speed_spring_v.length();
        vi_length_prev[0] = speed_spring_vi.length();
        is_accel_prev[0] = is_accel;
        v_goal_prev[0] = traj_v_goal.length();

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
            
            DrawCircleV((Vector2){traj.x, traj.y}, 4, DARKBLUE);                
            
            Vector2 gamepadPosition = {traj.x, traj.y};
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