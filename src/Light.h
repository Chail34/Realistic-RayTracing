#ifndef LIGHT_H
#define LIGHT_H

#include <vector>
#include <string>
#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cfloat>
#include "Vec3.h"
#include "Ray.h"
#include "Mesh.h"
#include "Sphere.h"
#include "Square.h"

#define D_PI  

enum LightType {
    LightType_Point,
    LightType_Sphere,
    LightType_Square,
    LightType_Mesh
};

struct RayLightIntersection{
    bool intersectionExists;
    unsigned int typeOfIntersectedObject;
    float t;
    Vec3 intersection;
    Vec3 normal;
    RayLightIntersection() : intersectionExists(false) , t(FLT_MAX) {}
};

class Light {

public:

    // ========== Attributs ==========

    Vec3 color ;
    Vec3 position ;
    LightType type ;
    Material material ;
    float powerCorrection ;
    bool isInCamSpace ;

    // Différentes formes possible
    Sphere sphere;
    Square square;
    Mesh mesh ;

    Light() : color(1.f, 1.f, 1.f), powerCorrection(1.f), isInCamSpace(false) {}

    // ========== Setter ==========
    void setPoint(Vec3 const & pointPosition){
        type = LightType_Point ;
        position = pointPosition ;
    }

    void setSphere(Vec3 const & center, float radius){
        type = LightType_Sphere ;
        position = center ;
        sphere.m_center = center ;
        sphere.m_radius = radius ;
        sphere.material.Material_light() ;
        sphere.build_arrays();
    }

    void setSquare(Vec3 const & center, Vec3 const & normal, float width = 1.f, float angle = 0.f){
        type = LightType_Square ;
        position = center ;
        square.setQuad(center, normal, width, angle);
        square.material.Material_light();
        square.build_arrays();
    }

    void setMesh(Mesh const & m){
        type = LightType_Mesh ;
        mesh = m ;
        mesh.material.Material_light();
        mesh.build_arrays();
        position = mesh.boundingBoxCenter() ;
    }

    // Change la position de la lumière, gère les différents types de lumières
    void setPosition(Vec3 const & newPosition){
        Vec3 delta = newPosition - position ;
        position = newPosition ;
        switch (type){
        case LightType_Point:
            break;

        case LightType_Sphere:
            sphere.m_center = position;
            sphere.build_arrays();
            break;
        
        case LightType_Square:
            square.translate(delta);
            square.build_arrays();
            break;
        
        case LightType_Mesh:
            mesh.translate(delta);
            mesh.build_arrays();
            mesh.build_bvh();
            break;
        }
    }

    // ========== Calcul des intersections possible ==========
    RayLightIntersection intersect(Ray const & ray){
        RayLightIntersection result;
        switch (type){
        case LightType_Point:
            break;

        case LightType_Sphere: {
            RaySphereIntersection intersection = sphere.intersect(ray);
            if(intersection.intersectionExists){
                result.intersectionExists = true ;
                result.typeOfIntersectedObject = 3 ;
                result.t = intersection.t ;
                result.intersection = intersection.intersection ;
                result.normal = intersection.normal ;
            }
            break;
        }
        
        case LightType_Square: {
            RaySquareIntersection intersection = square.intersect(ray);
            if(intersection.intersectionExists){
                result.intersectionExists = true ;
                result.typeOfIntersectedObject = 3 ;
                result.t = intersection.t ;
                result.intersection = intersection.intersection ;
                result.normal = intersection.normal ;
            }
            break;
        }
        
        case LightType_Mesh: {
            RayTriangleIntersection intersection = mesh.intersect(ray);
            if(intersection.intersectionExists){
                result.intersectionExists = true ;
                result.typeOfIntersectedObject = 3 ;
                result.t = intersection.t ;
                result.intersection = intersection.intersection ;
                result.normal = intersection.normal ;
            }
            break;
        }
        }

        return result ;
    }

    // ========== Helpers ==========

    // Random float in [0;x]
    float randomFloatUnder(float x) const {
        return static_cast <float> (rand()) / static_cast <float> (RAND_MAX/x);
    }

    // Random float in [0;1]
    float randomFloat() const {
        return static_cast <float> (rand()) / static_cast <float> (RAND_MAX);
    }

    // Random float in [-1;1]
    float randomUniform() const {
        return randomFloatUnder(2.f) - 1.f ;
    }

    // Random float in [-x;x]
    float randomUniform(float x) const {
        return randomUniform() * x ;
    }

    // Tirer un rayon un point uniformement sur la surface de la lumière
    void computeRandomPoint(Vec3 & pointPosition, Vec3 & pointNormal) const {
        switch (type)
        {
        case LightType_Point: {
            Vec3 rayOffset = Vec3(randomUniform(), randomUniform(), randomUniform());
            pointPosition = position + rayOffset ;
            pointNormal = Vec3(0,0,0);
            break;
        }

        case LightType_Sphere: {
            // Point de la sphère défini par 2 angles 

            break;
        }
        
        case LightType_Square: {
            Vec3 bottomLeft = square.vertices[0].position ;
            Vec3 right = square.vertices[1].position - bottomLeft ;
            Vec3 up = square.vertices[3].position - bottomLeft ;
            pointPosition = bottomLeft + right*randomFloat() + up*randomFloat() ;
            pointNormal = Vec3::cross(right,up);
            pointNormal.normalize();
            break;
        }

        case LightType_Mesh: {
            break;
        }

        }
    }

    Vec3 samplePoint() const {
        Vec3 pos, norm ;
        computeRandomPoint(pos, norm);
        return pos ;
    }

    // ========== OpenGL ==========
    void draw() const {
        switch (type)
        {
        case LightType_Sphere: {
            sphere.draw();
            break;
        }
        case LightType_Square: {
            square.draw();
            break;
        }

        case LightType_Mesh: {
            mesh.draw();
            break;
        }

        default:{
            break;
        }
        }
    }

};

#endif