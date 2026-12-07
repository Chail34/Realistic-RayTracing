#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

#include "BVH.h"
#include "Triangle.h"

// =======================================
// ========== Pour les deux BVH ==========
// =======================================

/*
Fonction qui dit si le rayon 'ray' entre en contact avec la boite englobante 'aabb'

- ray : rayon incident
- aabb : boite dont l'on veut vérifier si elle est sur notre route 
- tMax : distance maximal d'où on cherche l'intersection, on regarde pas plus loin
*/
bool intersectAABB(const Ray & ray, const AABB & aabb, float tMax)
{
    Vec3 rayOrigin = ray.origin() ;
    Vec3 rayDirection = ray.direction() ;
    float tmin = 0.0f ;
    float tmax = tMax ;
    float all_tmin[3] ;
    float all_tmax[3] ;

    // Calcul des tmin et tmax
    for(int i = 0 ; i < 3 ; i++){
        float t1 = (aabb.min[i] - rayOrigin[i]) / rayDirection[i] ;
        float t2 = (aabb.max[i] - rayOrigin[i]) / rayDirection[i] ;

        tmin = std::min(t1, t2);
        tmax = std::min(std::max(t1,t2), tmax);

        all_tmin[i] = tmin ;
        all_tmax[i] = tmax ;
    }

    // Calcul et vérification de l'intersection
    float firstIntersection  = std::max( std::max(all_tmin[0], all_tmin[1]), all_tmin[2] ) ;
    float secondIntersection = std::min( std::min(all_tmax[0], all_tmax[1]), all_tmax[2] ) ;

    return ((firstIntersection <= secondIntersection) && (secondIntersection > 0.0f));
}

// =====================================
// ========== BVH de maillage ==========
// =====================================

/*
Fonction d'initialisation de l'arbre BVH

- tri : tableau de triangles
*/
void BVH::build(std::vector<Triangle> & tri)
{
    // Initialisation
    triangles = tri ;
    unsigned int nbTriangles = triangles.size() ;
    nodes.clear();
    trianglesIndex.resize(nbTriangles);
    if(triangles.empty()) return ; // Si aucun triangles fin de la fonction

    // Calcul des centroid des triangles
    for(unsigned int i = 0 ; i < nbTriangles ; i++){
        Triangle t = triangles[i] ;
        trianglesIndex[i] = i ;
        triangles[i].centroid = (t.m_c[0] + t.m_c[1] + t.m_c[2]) / 3.0f ;
        triangles[i].updateAreaAndNormal();
    }

    // Création de la racine dans l'arbre
    nodes.reserve(2 * nbTriangles); // Taille max d'un arbre binaire
    Node root ;
    root.firstObject = 0 ;
    root.numberOfObjects = nbTriangles ;
    nodes.push_back(root);

    // Remplissage récursif de l'arbre
    updateBox(0);
    subdivide(0);
}


/*
Fonction de mise à jour de la boite englobante

- nodeIndex : indice du noeud dont la boite doit être recalculée
*/
void BVH::updateBox(int nodeIndex)
{
    Node & node = nodes[nodeIndex];
    node.aabb = AABB();
    for(unsigned int i = node.firstObject ; i < node.firstObject + node.numberOfObjects ; i++){
        Triangle t = triangles[trianglesIndex[i]] ;
        node.aabb.expand(t.m_c[0]);
        node.aabb.expand(t.m_c[1]);
        node.aabb.expand(t.m_c[2]);
    }
}


/*
Fonction de subdivision d'un noeud

- nodeIndex : indice du noeud a diviser en 2
*/
void BVH::subdivide(int nodeIndex)
{
    unsigned int nbTriangles = nodes[nodeIndex].numberOfObjects ;
    unsigned int firstObject = nodes[nodeIndex].firstObject ;

    // On vérifie qu'on doit encore subdiviser
    if(nbTriangles <= MAX_TRIANGLE) return ;

    // On coupe selon le plan le plus long de la boite des centroid, pas des triangles
    AABB centroidBox ;
    for(unsigned int i = firstObject ; i < firstObject + nbTriangles ; i++)
        centroidBox.expand(triangles[trianglesIndex[i]].centroid);
    int axis = centroidBox.longestAxis() ;
    float split = (centroidBox.min[axis] + centroidBox.max[axis]) * 0.5f ;

    // Réarrangement des triangles
    unsigned int a = firstObject ;
    unsigned int b = firstObject + nbTriangles ;
    while(a < b){
        if(triangles[trianglesIndex[a]].centroid[axis] < split) a++ ;
        else std::swap(trianglesIndex[a], trianglesIndex[--b]);
    }

    // Si les triangles sont regroupé et qu'on arrive pas a subdiviser
    unsigned int leftSideCount = a - firstObject ;
    if(leftSideCount == 0 || leftSideCount == nbTriangles) return ;

    // Création des noeuds enfants
    Node left, right ;
    left.firstObject = firstObject ;
    left.numberOfObjects = leftSideCount ;
    right.firstObject = a ;
    right.numberOfObjects = nbTriangles - leftSideCount ;

    int leftIndex = nodes.size() ;
    nodes.push_back(left);
    int rightIndex = nodes.size() ;
    nodes.push_back(right);

    nodes[nodeIndex].left = leftIndex ;
    nodes[nodeIndex].right = rightIndex ;
    nodes[nodeIndex].numberOfObjects = 0 ; // Seuls les feuilles contiennent des triangles

    // Mise à jour + récursion
    updateBox(leftIndex);
    updateBox(rightIndex);
    subdivide(leftIndex);
    subdivide(rightIndex);
}

/*
Fonction qui vérifie l'intersection entre le rayon et le triangle

- ray : rayon incident
- aabb : boite dont l'on veut vérifier si elle est sur notre route 
- outIntersection : information de l'intersection avec le triangle
*/
void BVH::intersectTriangle(const Ray & ray, unsigned int triangleIndex, Collision & outCollision) const
{
    const Triangle & triangle = triangles[triangleIndex] ;
    RayTriangleIntersection intersection = triangle.getIntersection(ray);

    if(intersection.intersectionExists && intersection.t < outCollision.t){
        outCollision.exists = true ;
        outCollision.t = intersection.t ;
        outCollision.triangleIndex = triangleIndex ;
        outCollision.w0 = intersection.w0 ;
        outCollision.w1 = intersection.w1 ;
        outCollision.w2 = intersection.w2 ;
    }
}


/*
Fonction qui vérifie que le rayon 'ray' parcours bien le noeud 'nodeIndex'

- ray : rayon incident
- aabb : boite dont l'on veut vérifier si elle est sur notre route 
- outIntersection : information de l'intersection avec le triangle
*/
void BVH::intersectNode(const Ray & ray, int nodeIndex, Collision & outCollision) const
{
    const Node & node = nodes[nodeIndex] ;
    if(!intersectAABB(ray, node.aabb, outCollision.t)) return ;

    unsigned int firstIndex = node.firstObject ;
    unsigned int nbTriangles = node.numberOfObjects ;
    if(node.isLeaf()){
        for(unsigned i = firstIndex ; i < firstIndex + nbTriangles ; i++)
            intersectTriangle(ray, trianglesIndex[i], outCollision);
        return ;
    }

    intersectNode(ray, node.left, outCollision);
    intersectNode(ray, node.right, outCollision);
}

/*
Fonction qui dit où le rayon touche

- ray : rayon incident
*/
Collision BVH::intersect(const Ray & ray) const
{
    Collision collision ;
    if(!nodes.empty()) intersectNode(ray, 0, collision);
    return collision;
}

// ====================================
// =========== BVH de scène ===========
// ====================================

void BVHScene::build(std::vector<BVHObject> & obj)
{
    // Initialisation
    nodes.clear();
    objects = obj ;
    unsigned int nbObjects = objects.size() ;
    objectsIndex.resize(nbObjects) ;
    if(objects.empty()) return ;

    // Indexation des objets
    for(unsigned int i = 0 ; i < nbObjects ; i++)
        objectsIndex[i] = i ;
    
    // Création de la racine
    nodes.reserve(nbObjects * 2) ;
    Node root ;
    root.firstObject = 0 ;
    root.numberOfObjects = nbObjects ;
    nodes.push_back(root);

    // Création récursive de l'arbre
    updateBox(0);
    subdivide(0);
}

void BVHScene::updateBox(int nodeIndex)
{
    Node & node = nodes[nodeIndex] ;
    node.aabb = AABB() ;
    for(unsigned int i = node.firstObject ; i < node.firstObject + node.numberOfObjects ; i++){
        const AABB & box = objects[objectsIndex[i]].aabb ;
        node.aabb.expand(box.min);
        node.aabb.expand(box.max);
    }
}

void BVHScene::subdivide(int nodeIndex)
{
    unsigned int firstObject = nodes[nodeIndex].firstObject ;
    unsigned int nbObjects = nodes[nodeIndex].numberOfObjects ;

    // Condition d'arrêt
    if(nbObjects <= MAX_OBJECT) return ;

    // On coupe selon le plan le plus long de la boite des centroid, pas des objets
    AABB centroidBox ;
    for(unsigned int i = firstObject ; i < firstObject + nbObjects ; i++)
        centroidBox.expand(objects[objectsIndex[i]].centroid);
    int axis = centroidBox.longestAxis() ;
    float split = (centroidBox.min[axis] + centroidBox.max[axis]) * 0.5f ;

    // Réarrangement des triangles
    unsigned int a = firstObject ;
    unsigned int b = firstObject + nbObjects ;
    while(a < b){
        if(objects[objectsIndex[a]].centroid[axis] < split) a++ ;
        else std::swap(objectsIndex[a], objectsIndex[--b]);
    }

    // Si les objects sont regroupé et qu'on arrive pas a subdiviser
    unsigned int leftSideCount = a - firstObject ;
    if(leftSideCount == 0 || leftSideCount == nbObjects) return ;

    // Création des noeuds enfants
    Node left, right ;
    left.firstObject = firstObject ;
    left.numberOfObjects = leftSideCount ;
    right.firstObject = a ;
    right.numberOfObjects = nbObjects - leftSideCount ;

    int leftIndex = nodes.size() ;
    nodes.push_back(left);
    int rightIndex = nodes.size() ;
    nodes.push_back(right);

    nodes[nodeIndex].left = leftIndex ;
    nodes[nodeIndex].right = rightIndex ;
    nodes[nodeIndex].numberOfObjects = 0 ; // Seuls les feuilles contiennent des triangles

    // Mise à jour + récursion
    updateBox(leftIndex);
    updateBox(rightIndex);
    subdivide(leftIndex);
    subdivide(rightIndex);
}