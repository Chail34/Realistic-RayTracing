#ifndef SCENE_H
#define SCENE_H

#include <vector>
#include <string>
#include "Mesh.h"
#include "Sphere.h"
#include "Square.h"
#include "Light.h"
#include "BVH.h"


#include <GL/glut.h>

#define RAY_LAUNCH_NUMBER 100
#define MAX_GLASS_BOUNCE 20
#define MAX_RECURSIVE_BOUNCE 20

class Scene ; // Déclaration anticipée pour TestingObject

struct RaySceneIntersection{
    bool intersectionExists;
    unsigned int typeOfIntersectedObject; 
    unsigned int objectIndex;
    float t; // "Distance" depuis la caméra
    RayTriangleIntersection rayTriangleIntersection;
    RaySphereIntersection raySphereIntersection;
    RaySquareIntersection raySquareIntersection;
    RayLightIntersection rayLightIntersection;
    RaySceneIntersection() : intersectionExists(false) , t(FLT_MAX) {}
};
// typeOfIntersectedObject :
// - 0 : Mesh 
// - 1 : Sphère 
// - 2 : Carré 
// - 3 : Lumière

// Structure pour tester les objects dans le BVH de scène
struct TestingObject {
    Scene * scene ; // Scene globale
    Ray const & ray ; // Rayon parcourant le BVH
    RaySceneIntersection & result ; // Résultat de l'intersection

    void operator()(BVHObject const & object, float & t) const ;
};


class Scene {
    std::vector< Mesh > meshes;
    std::vector< Sphere > spheres;
    std::vector< Square > squares;
    std::vector< Light > lights;

    BVHScene BVHscene ;

    Vec3 ambiantLight = Vec3(1,1,1) ;

public:

    Scene() {}

    void draw() {
        // iterer sur l'ensemble des objets, et faire leur rendu :
        for( unsigned int It = 0 ; It < meshes.size() ; ++It ) {
            Mesh const & mesh = meshes[It];
            mesh.draw();
        }
        for( unsigned int It = 0 ; It < spheres.size() ; ++It ) {
            Sphere const & sphere = spheres[It];
            sphere.draw();
        }
        for( unsigned int It = 0 ; It < squares.size() ; ++It ) {
            Square const & square = squares[It];
            square.draw();
        }
        for( unsigned int It = 0 ; It < lights.size() ; ++It ) {
            Light const & light = lights[It];
            light.draw();
        }
    }

// ========== Méthode pour le BVH de scène ==========

    // Élargie légèrement une boîte
    static void extendBox(AABB & aabb){
        const float epsilon = 1e-4f ;
        aabb.expand(aabb.min - Vec3(epsilon, epsilon, epsilon));
        aabb.expand(aabb.max + Vec3(epsilon, epsilon, epsilon));
    }

    // Créer un BVHObject
    static BVHObject createObject(AABB box, unsigned int type, unsigned int index){
        extendBox(box);
        BVHObject object ;
        object.aabb = box ;
        object.type = type ;
        object.index = index ;
        object.centroid = (box.min + box.max) * 0.5f ;
        return object ;
    }

    // Boite englobante d'un maillage
    static AABB aabbMesh(Mesh const & mesh){
        AABB aabb ;
        for(MeshVertex const & v : mesh.vertices)
            aabb.expand(v.position);
        return aabb ;
    }

    // Boite englobante d'une sphère
    static AABB aabbSphere(Sphere const & sphere){
        AABB aabb ;
        Vec3 radius = Vec3(sphere.m_radius, sphere.m_radius, sphere.m_radius);
        aabb.expand(sphere.m_center - radius);
        aabb.expand(sphere.m_center + radius);
        return aabb ;
    }

    // Construction du BVH de scène
    void buildBVHScene(){
        std::vector<BVHObject> objects ;

        for(unsigned int i = 0 ; i < meshes.size() ; i++)
            objects.push_back(createObject(aabbMesh(meshes[i]), 0, i));
        
        for(unsigned int i = 0 ; i < spheres.size() ; i++)
            objects.push_back(createObject(aabbSphere(spheres[i]), 1, i));

        for(unsigned int i = 0 ; i < squares.size() ; i++)
            objects.push_back(createObject(aabbMesh(squares[i]), 2, i));

        for(unsigned int i = 0 ; i < lights.size() ; i++){
            switch (lights[i].type)
            {
            case LightType_Sphere:
                objects.push_back(createObject(aabbSphere(lights[i].sphere), 3, i));
                break;
            
            case LightType_Square:
                objects.push_back(createObject(aabbMesh(lights[i].square), 3, i));
                break;

            case LightType_Mesh:
                objects.push_back(createObject(aabbMesh(lights[i].mesh), 3, i));
                break;
            
            default:
                break;
            }
        }

        BVHscene.build(objects);            
    }

// ========== Méthode de calcul de rayon ==========

    RaySceneIntersection computeIntersection(Ray const & ray, float tMax = FLT_MAX){
        RaySceneIntersection result ;
        TestingObject test{this, ray, result} ;
        BVHscene.intersect(ray, tMax, test);
        return result ;
    }

    RaySceneIntersection computeIntersectionBasic(Ray const & ray) 
    {
        RaySceneIntersection result;

        // On récupère le nombre d'objet de la scène
        unsigned int nb_mesh = meshes.size() ;
        unsigned int nb_sphere = spheres.size() ;
        unsigned int nb_square = squares.size() ;
        unsigned int nb_light = lights.size() ;

        // Début de la détection de l'intersection
        result.intersectionExists = false ;
        result.t = FLT_MAX ;

        // Parcours de tous les maillages
        for(unsigned int i = 0 ; i < nb_mesh ; i++){
           RayTriangleIntersection triangleIntersection = meshes[i].intersect(ray) ;
           if(triangleIntersection.intersectionExists && (triangleIntersection.t < result.t)){
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 0 ;
            result.objectIndex = i ;
            result.t = triangleIntersection.t ;
            result.rayTriangleIntersection = triangleIntersection ;
           }
        }

        // Parcours de toutes les sphères
        for(unsigned int i = 0 ; i < nb_sphere ; i++){
           RaySphereIntersection sphereIntersection = spheres[i].intersect(ray) ;
           if(sphereIntersection.intersectionExists && (sphereIntersection.t < result.t)){
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 1 ;
            result.objectIndex = i ;
            result.t = sphereIntersection.t ;
            result.raySphereIntersection = sphereIntersection ;
           }
        }

        // Parcours de tous les plans
        for(unsigned int i = 0 ; i < nb_square ; i++){
           RaySquareIntersection squareIntersection = squares[i].intersect(ray) ;
           if(squareIntersection.intersectionExists && (squareIntersection.t < result.t)){
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 2 ;
            result.objectIndex = i ;
            result.t = squareIntersection.t ;
            result.raySquareIntersection = squareIntersection ;
           }
        }

        // Parcours de toutes les lumières
        for(unsigned int i = 0 ; i < nb_light ; i++){
           RayLightIntersection lightIntersection = lights[i].intersect(ray) ;
           if(lightIntersection.intersectionExists && (lightIntersection.t < result.t)){
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 3 ;
            result.objectIndex = i ;
            result.t = lightIntersection.t ;
            result.rayLightIntersection = lightIntersection ;
           }
        }

        return result;
    }


    Vec3 rayTraceRecursive( Ray ray , int NRemainingBounces )
    {    
        // Plus de rebonds, on arrête
        if(NRemainingBounces <= 0) return Vec3(0.0f, 0.0f, 0.0f) ;
        
        const float epsilon = 0.001f ;
        RaySceneIntersection intersection = computeIntersection(ray);

        // Pas d'intersection, on arrête
        if(!intersection.intersectionExists) return Vec3(0.0f, 0.0f, 0.0f) ;
        
        // Paramètres de lumière et d'ombre
        Vec3 viewDirection = ray.direction() ;
        Material objectMaterial ;
        Vec3 normal ;
        Vec3 intersectionPoint ;
        
        // On récupère le type d'intersection (avec un maillage, une sphère ou un carré)
        getIntersectionType(intersection, intersectionPoint, normal, objectMaterial);

        if(intersection.typeOfIntersectedObject == 3)
            return lights[intersection.objectIndex].color ;

        
        // Cas Miroir
        if(objectMaterial.type == Material_Mirror && NRemainingBounces > 1){
            Vec3 reflectionDirection = reflection(ray, normal);
            Vec3 newRayOrigin = intersectionPoint + normal * epsilon ;
            Ray reflectionRay = Ray(newRayOrigin, reflectionDirection) ;
            Vec3 reflectionColor = rayTraceRecursive(reflectionRay, NRemainingBounces-1);
            return Vec3::compProduct(objectMaterial.specular_material, reflectionColor) ;
        }
                    
        // Cas Verre
        if(objectMaterial.type == Material_Glass){
            if(NRemainingBounces > 1){
                return glassColor(ray, normal, intersectionPoint, objectMaterial, NRemainingBounces);
            }else{
                return Vec3(0,0,0);
            }
        }

        // Cas diffus
        Vec3 color = Vec3::compProduct(ambiantLight, objectMaterial.ambient_material);
        for(Light & light : lights)
            color += directLight(intersectionPoint, normal, viewDirection, objectMaterial, light);
        
        return color ;
    }



    Vec3 rayTrace( Ray const & rayStart ) 
    {
        Vec3 color;
        color = rayTraceRecursive(rayStart, MAX_RECURSIVE_BOUNCE) ;
        return color;
    }

// ========== Méthodes de calcul de lumière ==========

    Vec3 phongLight(Material material, Vec3 normal, Vec3 intersectionPoint, Vec3 viewDirection)
    {

        // Coefficients du matériau
        Vec3 Kambiant  = material.ambient_material ;
        Vec3 Kdiffuse  = material.diffuse_material ;
        Vec3 Kspecular = material.specular_material ;
        double shininess = material.shininess ;

        // Direction du rayon vers la caméra
        Vec3 viewDirectionToCamera = -1.0f * viewDirection ;
        viewDirectionToCamera.normalize() ;

        // Lumière ambiante
        Vec3 Isa = lights[0].color ;
        Vec3 Ia = Vec3::compProduct(Isa, Kambiant) ; // Lumière réfléchie

        // Lumière diffuse et spéculaire
        Vec3 Id = Vec3(0.0f, 0.0f, 0.0f);
        Vec3 Is = Vec3(0.0f, 0.0f, 0.0f);
        for(Light & light : lights){ // Parcours de toutes les lumières de la scène
            Vec3 lightMaterial = light.color ;
            Vec3 lightVector = light.position - intersectionPoint ;
            lightVector.normalize() ;
            
            // Calcul du produit scalaire
            float dotLN = Vec3::dot(lightVector, normal) ;
            if(dotLN <= 0.f) continue ; // Lumière derrière l'objet

            // Lumière diffuse
            Id += Vec3::compProduct(lightMaterial, Kdiffuse) * dotLN ;

            // Lumière spéculaire
            Vec3 lightReflection = 2 * dotLN * normal - lightVector ;
            float dotRV = std::max(0.f, Vec3::dot(lightReflection, viewDirectionToCamera)) ;
            Is += Vec3::compProduct(lightMaterial, Kspecular) * pow(dotRV, shininess) ;
        }

        return Ia + Id + Is ;
    }

    float lightIntensity(Vec3 intersectionPoint, Light const & light, Vec3 normal)
    {
        Vec3 lightDirection = intersectionPoint - light.position ;
        lightDirection.normalize() ;

        // On va lancer plusieurs rayons à partir de notre source lumineuse pour calculer l'ombre
        RaySceneIntersection lightIntersection ;
        const float epsilon = 0.001f ;
        const float glassTransmission = 0.9f ;
        Vec3 newRayOrigin = intersectionPoint + normal * epsilon ;
        float lightTransmission = 0.0f ;

        // Echantillonnage du carré lumineux pour calculer l'ombrage
        for(unsigned int i = 0 ; i < RAY_LAUNCH_NUMBER ; i++){
            // Offset pour obtenir les ombres douces
            Vec3 rayPosition = light.samplePoint() ;
            Vec3 rayDirection = rayPosition - intersectionPoint ;
            float rayDistance = rayDirection.length() ;
            rayDirection.normalize() ;

            // Suivi du rayon d'ombre (ombre -> lumière)
            float transmission = 1.0f ;
            Vec3 origin = newRayOrigin ;
            float remainingDistance = rayDistance ;

            // Si l'objet rencontré est en verre, on génère une ombre plus légère
            for(unsigned int j = 0 ; j < MAX_GLASS_BOUNCE ; j++){

                // Calcul de l'intersection du i-ème rayon
                Ray newRayLight = Ray(origin, rayDirection) ;
                lightIntersection = computeIntersection(newRayLight, remainingDistance) ;

                // Verre déjà passé
                if(!lightIntersection.intersectionExists || lightIntersection.t >= remainingDistance) break ;

                // Si on touche une lumière (une lumière ne produit pas d'ombre)
                if(lightIntersection.typeOfIntersectedObject == 3) break ;
            
                // Obstacle pas en verre
                if(materialOf(lightIntersection).type != Material_Glass){
                    transmission = 0.0f ;
                    break ;
                }

                // Gestion passage dans le verre
                transmission *= glassTransmission ;
                float distanceInGlass = lightIntersection.t + epsilon ;
                origin = origin + distanceInGlass * rayDirection ;
                remainingDistance -= distanceInGlass ;
            }

            lightTransmission += transmission ;

        }

        return lightTransmission / float(RAY_LAUNCH_NUMBER) ;
    }

    float shadowIntensity(Vec3 origin, Vec3 direction, float distance){
        const float epsilon = 1e-3f ;
        const float glassTransmission = 0.9f ;
        float shadowTransmission = 1.0f ;
        float remainingDistance = distance ;

        // Passage dans un objet en verre
        for(unsigned int i = 0 ; i < MAX_GLASS_BOUNCE ; i++){
            
            RaySceneIntersection intersection = computeIntersection(Ray(origin, direction), remainingDistance);

            // Cas d'arrêt
            if(!intersection.intersectionExists || intersection.t >= remainingDistance) break ;
            if(intersection.typeOfIntersectedObject == 3) break ; // Une lumière ne fait pas d'ombre
            
            // Obstacle pas en verre -> pas de transmission
            if(materialOf(intersection).type != Material_Glass) return 0.0f ;

            // Traversée du verre
            shadowTransmission *= glassTransmission ;
            float distanceInGlass = intersection.t + epsilon ;
            origin = origin + distanceInGlass * direction ;
            remainingDistance -= distanceInGlass ;
        }

        return shadowTransmission ;
    }

    // Éclairage direct (diffus + spéculaire)
    Vec3 directLight(Vec3 intersectionPoint, Vec3 normal, Vec3 viewDirection, Material const & material, Light & light){
        const float epsilon = 1e-3f ;
        Vec3 viewDirectionToCamera = -1.f * viewDirection ;
        viewDirectionToCamera.normalize();
        Vec3 origin = intersectionPoint + normal * epsilon ;

        Vec3 sum = Vec3(0,0,0);
        for(unsigned int i = 0 ; i < RAY_LAUNCH_NUMBER ; i++){

            // Point aléatoire de la lumière
            Vec3 samplePosition, sampleNormal ;
            light.computeRandomPoint(samplePosition, sampleNormal);

            // Direction et distance vers la lumière
            Vec3 lightVector = samplePosition - intersectionPoint ;
            float lightDistance = lightVector.length() ;
            lightVector.normalize();

            // Rebond sur la lumière
            float dotLN = Vec3::dot(lightVector, normal);
            if(dotLN <= 0.0f) continue ;

            // Un carré n'éclaire que du côté de sa normale
            if(light.type == LightType_Square && (Vec3::dot(sampleNormal, -1.f * lightVector) <= 0.f)) continue ;

            // Calcul de l'ombre
            float shadow = shadowIntensity(origin, lightVector, lightDistance);
            if(shadow <= 0.0f) continue ;

            // Calcul de Phong
            Vec3 lightReflexion = 2.f * dotLN * normal - lightVector ;
            float dotRV = std::max(0.f, Vec3::dot(lightReflexion, viewDirectionToCamera)) ;
            Vec3 Id = Vec3::compProduct(light.color, material.diffuse_material) * dotLN ;
            Vec3 Is = Vec3::compProduct(light.color, material.specular_material) * pow(dotRV, material.shininess) ;

            // Accumulation
            sum += shadow * (Id + Is) ;
        }

        return sum / float(RAY_LAUNCH_NUMBER);
    }

    Vec3 reflection(Ray ray, Vec3 normal){
        Vec3 rayDirection = ray.direction() ;
        float reflectionAngle = Vec3::dot(rayDirection, normal);
        Vec3 reflectionDirection = rayDirection - 2 * reflectionAngle * normal ;
        return reflectionDirection ;
    }

    Vec3 refraction(Ray ray, Vec3 normal, float n1, float n2){

        Vec3 rayDirection = ray.direction() ;
        rayDirection.normalize();
        normal.normalize() ;

        // Snell-Descartes
        float cosRayDirection = Vec3::dot(rayDirection, normal);
        float eta = n1 / n2 ;

        // On vérifie la direction du rayon
        if(cosRayDirection > 0.0f){
            normal = Vec3(0,0,0) - normal ;
            eta = n2 / n1 ;
        }else{
            cosRayDirection = -cosRayDirection ;
        }

        float k = 1.0f - eta * eta * (1.0f - cosRayDirection * cosRayDirection);

        // Réflexion total interne
        if(k < 0.0f){return Vec3(0,0,0) ;}

        Vec3 refractionDirection = eta * rayDirection + (eta * cosRayDirection - sqrt(k)) * normal ;
        refractionDirection.normalize();
        return refractionDirection ;
    }

    Vec3 glassColor(Ray ray, Vec3 normal, Vec3 point, Material material, int remainingBounce){

        const float epsilon = 1e-4 ;
        Vec3 rayDirection = ray.direction();
        rayDirection.normalize();
        normal.normalize();

        // On test si le rayon entre dans le verre
        bool isEntering = Vec3::dot(rayDirection, normal) < 0.0f ;
        Vec3 normalTowardRay = isEntering ? normal : -1.0f * normal ;
        float eta = isEntering ? 1.0f / material.index_medium : material.index_medium ;
        float cos_i = -Vec3::dot(rayDirection, normalTowardRay) ;
        float k = 1.0f - eta * eta * (1.0f - (cos_i * cos_i));

        // Approximation de Schlick
        float r0 = (1.0f - material.index_medium) / (1.0f + material.index_medium);
        r0 *= r0 ; // on met au carré
        float cos_angle = isEntering ? cos_i : sqrtf(std::max(k, 0.0f));
        float reflexionCoeff = (k < 0) ? 1.0f : r0 + (1.0f - r0) * powf(1.0f - cos_angle, 5.0f);

        // Rayon réfléchi
        Vec3 reflexionDirection = rayDirection + 2.0f * cos_i * normalTowardRay ;
        Ray reflectedRay = Ray(point + epsilon * normalTowardRay, reflexionDirection);

        // Cas réflexion totale interne
        if(k < 0.0f)
            return rayTraceRecursive(reflectedRay, remainingBounce - 1);

        // Rayon réfracté
        Vec3 refractedDirection = eta * rayDirection + (eta * cos_i - sqrtf(k)) * normalTowardRay ;
        Ray refractedRay = Ray(point - epsilon * normalTowardRay, refractedDirection);

        // Calcul de la profondeur du rayon
        int currentDepth = MAX_RECURSIVE_BOUNCE - remainingBounce ;
        const int interfaceNumber = 2 ;

        if(currentDepth < interfaceNumber){
            // Calcul des rebonds d'entrée et de sortie du verre
            Vec3 reflexionColor = rayTraceRecursive(reflectedRay, remainingBounce - 1);
            Vec3 refractionColor = Vec3::compProduct(material.diffuse_material, rayTraceRecursive(refractedRay, remainingBounce - 1));
            // Pondération de Fresnel
            return (reflexionCoeff * reflexionColor + (1.0f - reflexionCoeff) * refractionColor) ;
        }

        // Si on est sur un rebond plus profond : tirage aléatoire
        if(float(std::rand()) / RAND_MAX < reflexionCoeff)
            return rayTraceRecursive(reflectedRay, remainingBounce - 1);
        return Vec3::compProduct(material.diffuse_material, rayTraceRecursive(refractedRay, remainingBounce - 1));
    }


// ========== Helpers ==========

Material materialOf(RaySceneIntersection raySceneIntersection)
{
    switch (raySceneIntersection.typeOfIntersectedObject){
    case 0: return meshes[raySceneIntersection.objectIndex].material ;
    case 1: return spheres[raySceneIntersection.objectIndex].material ;
    default: return squares[raySceneIntersection.objectIndex].material ;
    }
}

void getIntersectionType(RaySceneIntersection intersection, Vec3 & intersectionPoint, Vec3 & normal, Material & objectMaterial)
{
    unsigned int typeOfObject = intersection.typeOfIntersectedObject ;
    unsigned int objectIndex = intersection.objectIndex ;

    if(typeOfObject == 0){
        objectMaterial = meshes[objectIndex].material ;
        normal = intersection.rayTriangleIntersection.normal ;
        intersectionPoint = intersection.rayTriangleIntersection.intersection ;
    }

    if(typeOfObject == 1){
        objectMaterial = spheres[objectIndex].material ;
        normal = intersection.raySphereIntersection.normal ;
        intersectionPoint = intersection.raySphereIntersection.intersection ;
    }

    if(typeOfObject == 2){
        objectMaterial = squares[objectIndex].material ;
        normal = intersection.raySquareIntersection.normal ;
        intersectionPoint = intersection.raySquareIntersection.intersection ;
    }

    if(typeOfObject == 3){
        lights[objectIndex].material.Material_light() ; // On initialise le material
        objectMaterial = lights[objectIndex].material ;
        normal = intersection.rayLightIntersection.normal ;
        intersectionPoint = intersection.rayLightIntersection.intersection ;
    }
}

// Test une intersection
void intersectObject(BVHObject const & object, Ray const & ray, float & tMax, RaySceneIntersection & result){

    switch (object.type)
    {
    case 0 : { // Maillage
        RayTriangleIntersection intersection = meshes[object.index].intersect(ray) ;
        if(intersection.intersectionExists && (intersection.t < tMax)){
            tMax = intersection.t ;
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 0 ;
            result.objectIndex = object.index ;
            result.t = intersection.t ;
            result.rayTriangleIntersection = intersection ;
           }
        break;
    }

    case 1 : { // Sphère
        RaySphereIntersection intersection = spheres[object.index].intersect(ray) ;
        if(intersection.intersectionExists && (intersection.t < tMax)){
            tMax = intersection.t ;
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 1 ;
            result.objectIndex = object.index ;
            result.t = intersection.t ;
            result.raySphereIntersection = intersection ;
        }
        break;
    }

    case 2 : { // Square
        RaySquareIntersection intersection = squares[object.index].intersect(ray) ;
        if(intersection.intersectionExists && (intersection.t < tMax)){
            tMax = intersection.t ;
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 2 ;
            result.objectIndex = object.index ;
            result.t = intersection.t ;
            result.raySquareIntersection = intersection ;
        }
        break;
    }

    case 3 : { // Light
        RayLightIntersection intersection = lights[object.index].intersect(ray) ;
           if(intersection.intersectionExists && (intersection.t < tMax)){
            tMax = intersection.t ;
            result.intersectionExists = true ;
            result.typeOfIntersectedObject = 3 ;
            result.objectIndex = object.index ;
            result.t = intersection.t ;
            result.rayLightIntersection = intersection ;
           }
        break;
    }
    
    default:
        break;
    }

}

// ========== Définitions des scènes ==========

    void setup_sphere() {
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        // {
        //     lights.resize( lights.size() + 1 );
        //     Light & light = lights[lights.size() - 1];
        //     light.position = Vec3(-5,5,5);
        //     // light.radius = 2.5f;
        //     light.powerCorrection = 2.f;
        //     light.type = LightType_Point;
        //     light.color = Vec3(1,1,1);
        //     light.isInCamSpace = false;
        // }

        { // Light quad
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.color = Vec3(1,1,1);
            light.setSquare(Vec3(0.f, 1.99f, 0.f), Vec3(0.f, -1.f, 0.f), 1.0f);
        }

        {
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(1. , 0. , 0.);
            s.m_radius = 1.f;
            s.build_arrays();
            s.material.type = Material_Diffuse_Blinn_Phong;
            s.material.diffuse_material = Vec3( 1.,0.,0 );
            s.material.specular_material = Vec3( 0.2,0.2,0.2 );
            s.material.shininess = 20;
        }
        {
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(-1. , 0. , 0.);
            s.m_radius = 0.5f;
            s.build_arrays();
            s.material.type = Material_Diffuse_Blinn_Phong;
            s.material.diffuse_material = Vec3( 0.,1.,0 );
            s.material.specular_material = Vec3( 0.2,0.2,0.2 );
            s.material.shininess = 20;
        }

        buildBVHScene();
    }

    void setup_square() {
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        {
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.position = Vec3(-5,5,5);
            // light.radius = 2.5f;
            light.powerCorrection = 2.f;
            light.type = LightType_Point;
            light.color = Vec3(1,1,1);
            light.isInCamSpace = false;
        }

        {
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0., 1., 1. );
            s.material.specular_material = Vec3( 0.8,0.8,0.8 );
            s.material.shininess = 20;
        }

        buildBVHScene();
    }

    void setup_cornell_box(){
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();

        // {
        //     lights.resize( lights.size() + 1 );
        //     Light & light = lights[lights.size() - 1];
        //     light.position = Vec3( 0.0, 1.5, 0.0 );
        //     // light.radius = 2.5f;
        //     light.powerCorrection = 2.f;
        //     light.type = LightType_Point;
        //     light.color = Vec3(1,1,1);
        //     light.isInCamSpace = false;
        // }

        { // Light quad
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.color = Vec3(1,1,1);
            light.setSquare(Vec3(0.f, 1.999f, 0.f), Vec3(0.f, -1.f, 0.f), 2.f);
        }

        { //Back Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.,0.,1. );
            s.material.specular_material = Vec3( 0.,0.,1. );
            s.material.shininess = 16;
            // s.material.type = Material_Mirror ;
        }

        { //Left Wall

            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.rotate_y(90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 1.,0.,0. );
            s.material.shininess = 16;
        }

        { //Right Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(-90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.0,1.0,0.0 );
            s.material.specular_material = Vec3( 0.0,1.0,0.0 );
            s.material.shininess = 16;
        }

        { //Floor
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(-90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Ceiling
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        // { //Front Wall
        //     squares.resize( squares.size() + 1 );
        //     Square & s = squares[squares.size() - 1];
        //     s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
        //     s.translate(Vec3(0., 0., -2.));
        //     s.scale(Vec3(2., 2., 1.));
        //     s.rotate_y(180);
        //     s.build_arrays();
        //     s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
        //     s.material.specular_material = Vec3( 1.0,1.0,1.0 );
        //     s.material.shininess = 16;
        // }


        { //GLASS Sphere

            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(1.0, -1.25, 0.5);
            s.m_radius = 0.75f;
            s.build_arrays();
            s.material.type = Material_Glass;
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
            s.material.transparency = 1.0;
            s.material.index_medium = 1.4;
        }


        { //MIRRORED Sphere
            spheres.resize( spheres.size() + 1 );
            Sphere & s = spheres[spheres.size() - 1];
            s.m_center = Vec3(-1.0, -0.25, -0.5);
            s.m_radius = 0.75f;
            s.build_arrays();
            s.material.type = Material_Mirror;
            s.material.diffuse_material = Vec3( 1.0, 1.0, 1.0 );
            s.material.specular_material = Vec3(  1.0, 1.0, 1.0 );
            s.material.shininess = 16;
            s.material.transparency = 0.;
            s.material.index_medium = 0.;
        }

        buildBVHScene();
    }

    void setup_mesh(){
        meshes.clear();
        spheres.clear();
        squares.clear();
        lights.clear();
    
        // {
        //     lights.resize( lights.size() + 1 );
        //     Light & light = lights[lights.size() - 1];
        //     light.position = Vec3( 0.0, 1.5, 1.0 );
        //     // light.radius = 2.5f;
        //     light.powerCorrection = 2.f;
        //     light.type = LightType_Point;
        //     light.color = Vec3(1,1,1);
        //     light.isInCamSpace = false;
        // }

        { // Light quad
            lights.resize( lights.size() + 1 );
            Light & light = lights[lights.size() - 1];
            light.color = Vec3(1,1,1);
            light.setSquare(Vec3(0.f, 1.9999f, 0.f), Vec3(0.f, -1.f, 0.f), 1.2f);
        }

        {
            meshes.resize( meshes.size() + 1 );
            Mesh & mesh = meshes[meshes.size() - 1];
            mesh.loadOFF( "data/mario64.off" );
            mesh.centerAndScaleToUnit();
            mesh.scale(Vec3(1.5f, 1.5f, 1.5f));
            mesh.translate(Vec3(0.0f, 0.0f, -0.9f));
            mesh.rotate_x(-90.0f);
            mesh.build_arrays();
            mesh.material.diffuse_material = Vec3(1.0, 0.0, 0.0); // Couleur glace : Vec3( 0.741,0.871,0.925 )
            mesh.material.specular_material = Vec3( 0.8, 0.8, 0.8 );
            mesh.material.ambient_material = Vec3(1.0, 0.0, 0.0);
            mesh.material.shininess = 20;
            mesh.material.type = Material_Glass ;
        }

        { //Back Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.,0.,1. );
            s.material.specular_material = Vec3( 0.,0.,1. );
            s.material.shininess = 16;
            // s.material.type = Material_Mirror ;
        }

        { //Left Wall

            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.scale(Vec3(2., 2., 1.));
            s.translate(Vec3(0., 0., -2.));
            s.rotate_y(90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.,0.,0. );
            s.material.specular_material = Vec3( 1.,0.,0. );
            s.material.shininess = 16;
        }

        { //Right Wall
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_y(-90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 0.0,1.0,0.0 );
            s.material.specular_material = Vec3( 0.0,1.0,0.0 );
            s.material.shininess = 16;
        }

        { //Floor
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(-90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        { //Ceiling
            squares.resize( squares.size() + 1 );
            Square & s = squares[squares.size() - 1];
            s.setQuad(Vec3(-1., -1., 0.), Vec3(1., 0, 0.), Vec3(0., 1, 0.), 2., 2.);
            s.translate(Vec3(0., 0., -2.));
            s.scale(Vec3(2., 2., 1.));
            s.rotate_x(90);
            s.build_arrays();
            s.material.diffuse_material = Vec3( 1.0,1.0,1.0 );
            s.material.specular_material = Vec3( 1.0,1.0,1.0 );
            s.material.shininess = 16;
        }

        buildBVHScene();
    }

};

// A besoin de la classe Scene en entier pour être défini
inline void TestingObject::operator()(BVHObject const & object, float & t) const {
    scene->intersectObject(object, ray, t, result);
}

#endif
