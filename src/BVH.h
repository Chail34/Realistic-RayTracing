#ifndef BVH_H
#define BVH_H

#include <cfloat>
#include <vector>
#include "AABB.h"
#include "Triangle.h"

// ========== Pour les deux BVH ==========

// Noeud BVH
struct Node
{
    AABB aabb ;
    int left  = -1 ; // Fils gauche
    int right = -1 ; // Fils droit
    unsigned int firstObject = 0 ;
    unsigned int numberOfObjects = 0 ;
    bool isLeaf() const {return left < 0 ;}
};

bool intersectAABB(const Ray & ray, const AABB & aabb, float tMax) ;

/* ========== BVH de maillage ==========
*  Les feuilles contiennent les triangles
*/

// Collision BVH
struct Collision 
{
    bool exists = false ;
    float t = FLT_MAX ;
    unsigned int triangleIndex = 0 ;
    // Coordonnées barycentriques du point d'impact sur le triangle
    float w0 = 0.0f ;
    float w1 = 0.0f ; // u
    float w2 = 0.0f ; // v
};

// Squelette BVH
class BVH {
    
    public:
        // Nombre de triangles maximal par feuille
        static const unsigned int MAX_TRIANGLE = 5 ;

        // Attributs de l'arbre
        std::vector<Triangle> triangles ;
        std::vector<unsigned int> trianglesIndex ;
        std::vector<Node> nodes ;

        // Méthodes de création et de parcours de l'arbre
        void build(std::vector<Triangle> & tri);
        Collision intersect(const Ray & ray) const ;

    private:
        void updateBox(int nodeIndex);
        void subdivide(int nodeIndex);
        // Méthodes des différentes intersections
        void intersectNode(Ray const & ray, int nodeIndex, Collision & outCollision) const ;
        void intersectTriangle(const Ray & ray, unsigned int triangleIndex, Collision & outCollision) const ;
};

/* ========== BVH de scène ==========
*  Les feuilles contiennent les objets de la scène
*/

struct BVHObject
{
    AABB aabb ;
    Vec3 centroid ;
    unsigned int type = -1 ; // typeOfIntersectedObject
    unsigned int index = -1 ;
};

class BVHScene {

    public:

        // Nombre d'objet maximal par feuille
        static const unsigned int MAX_OBJECT = 2 ;

        // Attributs de l'arbre
        std::vector<BVHObject> objects ;
        std::vector<unsigned int> objectsIndex ;
        std::vector<Node> nodes ;

        // Méthodes de création et de parcours de l'arbre
        void build(std::vector<BVHObject> & obj);

        template<typename T>
        void intersect(const Ray & ray, float & tMax, T && testingObject) const {
            if(!nodes.empty()) intersectNode(ray, 0, tMax, testingObject);
        }

    private:

        void updateBox(int nodeIndex) ;
        void subdivide(int nodeIndex) ;

        template<typename T>
        void intersectNode(Ray const & ray, int nodeIndex, float & tMax , T & testingObject) const {
            const Node & node = nodes[nodeIndex] ;
            if(!intersectAABB(ray, node.aabb, tMax)) return ;

            unsigned int firstIndex = node.firstObject ;
            unsigned int nbObject = node.numberOfObjects ;
            if(node.isLeaf()){
                for(unsigned i = firstIndex ; i < firstIndex + nbObject ; i++)
                    testingObject(objects[objectsIndex[i]], tMax); // C'est ici qu'on récupère les objets
                return ;
            }

            intersectNode(ray, node.left, tMax, testingObject);
            intersectNode(ray, node.right, tMax, testingObject);
        }
};

    
#endif