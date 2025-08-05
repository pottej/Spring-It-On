#pragma once

#include "raylib.h"
#include "common.h"

#define FLT_EPSILON (0.0001f)

struct vec2
{
    float x;
    float y;
    vec2() : x(0), y(0) {}
    vec2(float f) : x(f), y(f) {}
    vec2(float x, float y) : x(x), y(y) {}

    // auto conversion to raylib
    operator Vector2() const
    {
        Vector2 tmp;
        tmp.x = x;
        tmp.x = y;
        return tmp;
    }

    vec2(const Vector2& other)
    {
        x = other.x;
        y = other.x;
    }

    float length() const { return sqrtf( length_squared() ); }
    float length_squared() const { return  (x*x) + (y*y); }

    static vec2 get_normalized(const vec2& other)
    {
        vec2 normal = other;
        float length_squared = other.length_squared();
        if(length_squared < FLT_EPSILON)
        {
            return vec2(0,0);
        }

        normal /= sqrtf(length_squared);
        return normal;
    }

    void normalize()
    {
        *this = get_normalized(*this);
    }

    vec2 get_normalized() const
    {
        return get_normalized(*this);
    }

    static float dot(const vec2& lhs, const vec2& rhs)
    {
        return (lhs.x * rhs.x) + (lhs.y * rhs.y);
    }

    static vec2 clamp(vec2 v, vec2 min, vec2 max)
    {
        v.x = ::clamp(v.x, min.x, max.x);
        v.y = ::clamp(v.y, min.y, max.y);

        return v;
    }

    void clamp(vec2 min, vec2 max)
    {
        *this = clamp(*this, min, max);
    }

    float dot(const vec2& other)
    {
        return dot(*this, other);
    }

    static vec2 get_perpendicular(const vec2& a)
    {
        return vec2(a.y, -a.x);
    }

    vec2 get_perpendicular() const
    {
        return get_perpendicular(*this);
    }

    friend float operator|(vec2 a, const vec2& b)
    {
        return dot(a, b);
    }

    vec2 operator +=(const vec2& other)
    {
        x += other.x;
        y += other.y;
        return *this;
    }

    friend vec2 operator +(vec2 a, const vec2& b)
    {
        return vec2(a.x + b.x, a.y + b.y);
    }

    vec2& operator -=(const vec2& other)
    {
        x -= other.x;
        y -= other.y;
        return *this;
    }

    friend vec2 operator -(vec2 a, const vec2& b) 
    {
        return vec2(a.x - b.x, a.y - b.y);
    }

    friend vec2 operator -(vec2 a) 
    {
        return vec2(-a.x, -a.y);
    }

    vec2& operator *=(const vec2& other)
    {
        x *= other.x;
        y *= other.y;
        return *this;
    }

    friend vec2 operator *(vec2 a, const vec2& b) 
    {
        return vec2(a.x * b.x, a.y * b.y);
    }

    vec2& operator /=(const vec2& other)
    {
        x /= other.x;
        y /= other.y;
        return *this;
    }

    friend vec2 operator /(vec2 a, const vec2& b) 
    {
        return vec2(a.x / b.x, a.y / b.y);
    }

    // Scalar ops
    vec2& operator *=(const float& scaler)
    {
        x *= scaler;
        y *= scaler;
        return *this;
    }

    friend vec2 operator *(vec2 a, const float& scaler)
    {
        return vec2(a.x * scaler, a.y * scaler);
    }

    vec2& operator +=(const float& scaler)
    {
        x += scaler;
        y += scaler;
        return *this;
    }

    friend vec2 operator +(vec2 a, const float& scaler)
    {
        return vec2(a.x + scaler, a.y + scaler);
    }

    vec2& operator -=(const float& scaler)
    {
        x -= scaler;
        y -= scaler;
        return *this;
    }

    friend vec2 operator -(vec2 a, const float& scaler)
    {
        return vec2(a.x - scaler, a.y - scaler);
    }


};
