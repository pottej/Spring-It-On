#include "common.h"
#include "vec2.h"

//--------------------------------------

void spring_character_update(
    float& x, 
    float& v, 
    float& a, 
    float v_goal, 
    float halflife, 
    float max_accel,
    float dt)
{
    if( fabsf(v_goal - v) > max_accel * dt)
    {
        v_goal = v +  (dt * max_accel * ((v_goal - v) > 0.0f ? 1.0f : -1.0f));
    }

    float y = halflife_to_damping(halflife) / 2.0f;	
    float j0 = v - v_goal;
    float j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + v_goal * dt + x;
    v = eydt*(j0 + j1*dt) + v_goal;
    a = eydt*(a - j1*y*dt);
}

float halflife_to_lag(float halflife)
{
	return halflife / 0.69314718056f;
}

float lag_to_halflife(float lag)
{
	return lag * 0.69314718056f;
}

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

void spring_character_update(
    vec2& x, 
    vec2& v, 
    vec2& a, 
    vec2 v_goal, 
    float halflife, 
    float max_accel,
    float dt)
{
    vec2 v_diff = v_goal - v;
    float v_diff_length = v_diff.length();
    vec2 v_diff_dir = v_diff_length > 0.0001f ? v_diff / v_diff_length : vec2(0.0f);

    if( v_diff.length() > max_accel * dt)
    {
        v_goal = v +  (dt * max_accel * v_diff_dir);
    }

    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = v - v_goal;
    vec2 j1 = a + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(((-j1)/(y*y)) + ((-j0 - j1*dt)/y)) + 
        (j1/(y*y)) + j0/y + v_goal * dt + x;
    v = eydt*(j0 + j1*dt) + v_goal;
    a = eydt*(a - j1*y*dt);
}

void spring_character_predict(
    float px[], 
    float pv[], 
    float pa[], 
    int count,
    float x, 
    float v, 
    float a, 
    float v_goal, 
    float halflife,
    float max_accel,
    float dt)
{
    for (int i = 0; i < count; i++)
    {
        px[i] = x; 
        pv[i] = v; 
        pa[i] = a;
    }

    for (int i = 0; i < count; i++)
    {
        spring_character_update(px[i], pv[i], pa[i], v_goal, halflife, max_accel, i * dt);
    }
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
float t_prev[HISTORY_MAX];

 int GuiValueBoxFloat(Rectangle bounds, const char *text, float *value, bool editMode)
 {
    char textValue[RAYGUI_VALUEBOX_MAX_CHARS + 1] = "\0";
    sprintf(textValue, "%2.2f", *value);
    return GuiValueBoxFloat(bounds, text, textValue, value, editMode);
 }

int main(void)
{
    // Init Window
    
    const int screenWidth = 640;
    const int screenHeight = 360;

    InitWindow(screenWidth, screenHeight, "raylib [springs] example - controller");

    // Init Variables

    float halflife = 0.1f;
    float max_accel = 3000.0f;
    float dt = 1.0 / 60.0f;
    float timescale = 240.0f;
    float velscale = 1.0f;
    float goalOffset = 600;
    float t = 0.0;
    
    SetTargetFPS(1.0f / dt);

    // Trajectory
    
    vec2 traj(screenWidth / 2.0f, screenHeight / 2.0f);
    vec2 trajv(0.0f, 0.0f);
    vec2 trajvi(0.0f, 0.0f);
    vec2 traja(0.0f, 0.0f);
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
        }
        
        // Controller
        
        GuiSliderBar((Rectangle){ 100, 20, 240, 20 }, "halflife", TextFormat("%5.3f", halflife), &halflife, 0.0f, 1.0f);
        GuiSliderBar((Rectangle){ 100, 40, 240, 20 }, "max accel", TextFormat("%5.3f", max_accel), &max_accel, 0.0f, 5000.0f);
        GuiValueBoxFloat((Rectangle){ 100, 60, 120, 20 }, "speed", &v_length_prev[0], false);

        // Update Spring
        
        float gamepadx = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X);
        float gamepady = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y);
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
        
        traj_v_goal = 250.0f * vec2(gamepadx, gamepady);

        t += dt;
        
        //spring_character_update(traj, trajv, traja, traj_v_goal, halflife, max_accel, dt);
        velocity_spring_character_update(traj, trajv, trajvi, traja, traj_v_goal, halflife, max_accel, dt);
        
        
        traj_prev[0] = traj;
        t_prev[0] = t;
        v_length_prev[0] = trajv.length();
        vi_length_prev[0] = trajvi.length();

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
                Vector2 x_start = {goalOffset - (t - t_prev[i + 0]) * timescale, screenHeight - velscale * v_length_prev[i]};
                Vector2 x_stop  = {goalOffset - (t - t_prev[i + 1]) * timescale, screenHeight - velscale * v_length_prev[i +1]};
            
                DrawLineV(x_start, x_stop, DARKGREEN);                
                DrawCircleV(x_start, 2, DARKGREEN);

                x_start = {goalOffset - (t - t_prev[i + 0]) * timescale, screenHeight - velscale * vi_length_prev[i]};
                x_stop  = {goalOffset - (t - t_prev[i + 1]) * timescale, screenHeight - velscale * vi_length_prev[i +1]};
            
                DrawLineV(x_start, x_stop, MAROON);                
                DrawCircleV(x_start, 2, MAROON);
            }
            
            DrawCircleV((Vector2){traj.x, traj.y}, 4, DARKBLUE);                
            
            Vector2 gamepadPosition = {60, 300};
            Vector2 gamepadStickPosition = {gamepadPosition.x + gamepadx * 25, gamepadPosition.y + gamepady * 25};
            DrawCircleLines(gamepadPosition.x, gamepadPosition.y, 25, DARKPURPLE);
            DrawCircleV(gamepadPosition, 3, DARKPURPLE);                
            DrawCircleV(gamepadStickPosition, 3, DARKPURPLE);                
            DrawLineV(gamepadPosition, gamepadStickPosition, DARKPURPLE);
            
        EndDrawing();
        
    }

    CloseWindow();

    return 0;
}