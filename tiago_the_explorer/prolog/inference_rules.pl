/*  TASK 1.2 - FINAL PROJECT
    Defines higher-level predicates that Tiago can infer at runtime by combining the base predicates defined in Assignment 3

    See:
    - Lecture 6 slides -> theoretical foundations of knowledge representation
    - Tutorial 6 slides -> how to use Prolog
    - https://food-ninja.github.io/WebKat-MealRobot// ->  examples of combining elementary spatial relations into complex predicates

    Used AI for:
        - Understanding how to load the existing KB and elementary properties so they can be reused to build new predicates
        - Basic debugging to check syntax errors and support the refining of the code
*/


% ------------ Load the properties from the ontology ------------

/* Dynamic facts loaded from tiago_environment.owl at startup
    
    "dynamic <name>/2" =  predicate with two arguments that can start empty and will be dynamically updated from the outside

    - subclass_of = tag <SubClassOf> of .owl file -> eg: subclass_of('Beverage', 'Container')
    - class_assertion = tag <ClassAssertion> of .owl file -> eg: class_assertion(coke_can, 'Soda')
    - inverse_property = tag <InverseObjectProperties> of .owl file -> inverse_property(leftOf, rightOf)
*/
:- dynamic subclass_of/2. 
:- dynamic class_assertion/2.
:- dynamic inverse_property/2.

/* Dynamic facts observed, asserted and updated at runtime from the KB 
    => Fluent discovered from symbol_library.cpp = base predicates used:
        - on(obj_a,obj_b)
        - leftOf(obj_a,obj_b)
        - rightOf(obj_a,obj_b)
*/
:- dynamic on/2.
:- dynamic leftOf/2.
:- dynamic rightOf/2.

/* Reasoning about the hierarchical structure
   => implement superclass-subclass relations in the ontology
   the trans makes this a transitive relation, so that if A is a subclass of B and B is a subclass of C, then A is a subclass of C
   the subclass trans with the mid variable allows with recursion to find the superclass of a subclass, even if it is not directly connected to the subclass
   if sub and super are already connected directly, then "Mid" is not needed and the first rule will be used because no mid between them is found
*/
subclass_trans(Sub, Super):- subclass_of(Sub, Super).
subclass_trans(Sub, Super):- subclass_of(Sub, Mid), subclass_trans(Mid, Super).

/* Assert instances into their respective classes of membership (respecting the hierarchical structure) 
Basically we do the same as with the subclass_trans but now for individual objects not just classes (if an object (coke can) is a soda it must be a beverage*/
is_a(Individual, Class):- class_assertion(Individual, Class).
is_a(Individual, SuperClass):- class_assertion(Individual, SubClass), subclass_trans(SubClass, SuperClass).


% ------------ Define utility predicates ------------

/* Define the fact that states if predicate P1 is the inverse of the predicate P2 (and viceversa) */
are_inverse(P1, P2):- inverse_property(P1, P2).
are_inverse(P1, P2):- inverse_property(P2, P1).

/* Infer if Obj1 is on the left of Obj2 <=>
    - Obj1 is detected as on the left of Obj2
    - Obj1 is an 'Object' (safety check)
    - Obj2 is an 'Object' (safety check)
    OR
    - leftOf and rightOf are inverse predicates 
    - Obj2 is detected as on the right of Obj1
    - Obj1 is an 'Object' (safety check)
    - Obj2 is an 'Object' (safety check)
*/
inferredLeftOf(Obj1, Obj2):- leftOf(Obj1, Obj2), is_a(Obj1, 'Object'), is_a(Obj2, 'Object').
inferredLeftOf(Obj1, Obj2):- are_inverse(leftOf, rightOf), rightOf(Obj2, Obj1), is_a(Obj1, 'Object'), is_a(Obj2, 'Object').

/* Infer if Obj1 is on the right of Obj2 <=>
    - Obj1 is detected as on the right of Obj2
    - Obj1 is an 'Object' (safety check)
    - Obj2 is an 'Object' (safety check)
    OR
    - leftOf and rightOf are inverse predicates 
    - Obj2 is detected as on the left of Obj1
    - Obj1 is an 'Object' (safety check)
    - Obj2 is an 'Object' (safety check)
*/
inferredRightOf(Obj1, Obj2):- rightOf(Obj1, Obj2), is_a(Obj1, 'Object'), is_a(Obj2, 'Object').
inferredRightOf(Obj1, Obj2):- are_inverse(leftOf, rightOf), leftOf(Obj2, Obj1), is_a(Obj1, 'Object'), is_a(Obj2, 'Object').

/* supportedBy(Obj,Surface) <=>
    - Obj is a 'MovableObject'
    - Surface is a 'SupportSurface'
    - Obj is on Surface
*/
supportedBy(Obj, Surface):- is_a(Obj, 'MovableObject'), is_a(Surface, 'SupportSurface'), on(Obj, Surface).


% ------------ Define the new predicates ------------
/* 1) positionedDirectlyOnFloor(Obj) <=>
    - Surface is a 'Floor'
    - Obj is an 'Object'
    - Obj is on Surface
*/
positionedDirectlyOnFloor(Obj):- is_a(Surface, 'Floor'), is_a(Obj, 'Object'), on(Obj, Surface).

/* 2) nextToOnSupport(Obj1,Obj2,Surface) <=>
    - Obj1 is supported by the Support Surface (=> re-use supportedBy predicates)
    - Obj2 is supported by the Support Surface (=> re-use supportedBy predicates)
    - Obj1 != Obj2
    - Obj1 is on the left of Obj2 or Obj1 is on the right of Obj2
*/
nextToOnSupport(Obj1, Obj2, Surface) :-
    supportedBy(Obj1, Surface),
    supportedBy(Obj2, Surface),
    Obj1 \= Obj2, 
    (inferredLeftOf(Obj1, Obj2) ; inferredRightOf(Obj1, Obj2)).

/* 3) beverageOnSupport(Obj,Surface) <=>
    - Obj is supported by the Support Surface (=> re-use supportedBy predicates)
    - Obj is a 'Beverage'
*/
beverageOnSupport(Obj, Surface):- supportedBy(Obj, Surface), is_a(Obj, 'Beverage').

/* 4) containerOnSupport(Obj,Surface) <=>
    - Obj is supported by the Support Surface (=> re-use supportedBy predicates)
    - Obj is a 'Container'
*/
containerOnSupport(Obj, Surface):- supportedBy(Obj, Surface), is_a(Obj, 'Container').