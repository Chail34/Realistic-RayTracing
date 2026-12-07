#ifndef MATERIAL_H
#define MATERIAL_H

#include "imageLoader.h"
#include "Vec3.h"
#include <cmath>

#include <GL/glut.h>

enum MaterialType {
    Material_Diffuse_Blinn_Phong ,
    Material_Glass,
    Material_Mirror,
    Material_Light
};


struct Material {
    Vec3 ambient_material;
    Vec3 diffuse_material;
    Vec3 specular_material;
    double shininess;

    float index_medium;
    float transparency;

    MaterialType type;

    Material() {
        type = Material_Diffuse_Blinn_Phong;
        transparency = 0.0;
        index_medium = 1.0;
        ambient_material = Vec3(0., 0., 0.);
        shininess = 1.0 ;
    }

    void Material_light(){
        type = Material_Light ;
        transparency = 0.0 ;
        index_medium = 1.0 ;
        ambient_material = Vec3(1., 1., 1.) ;
        diffuse_material = Vec3(1., 1., 1.) ;
        specular_material = Vec3(1., 1., 1.) ;
        shininess = 1.0 ;
    }
};



#endif // MATERIAL_H
