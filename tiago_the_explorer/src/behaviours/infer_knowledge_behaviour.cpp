/* FINAL PROJECT - TASK 1.3
    Cpp file of the behavior to infer the predicates discovered during the exploration by Tiago

    See: 
        - https://www.swi-prolog.org/pldoc/man?section=embedded
        - https://www.swi-prolog.org/pldoc/man?section=sigembedded
        - https://www.swi-prolog.org/pldoc/man?section=calling-prolog-from-c
        - https://www.swi-prolog.org/pldoc/man?section=cpp2-plfunctor
        - https://leethomason.github.io/tinyxml2/

    Used AI for: 
        - support about where located the new behavior for infering the knowledgment discovered during the exploration
        - support about understanding the documentation to link Prolog and C++, and to understand/use TinyXML-2
        - support for coding and debugging
*/

#include "tiago_the_explorer/behaviours/infer_knowledge_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <SWI-Prolog.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h> 

// Define the static member used
std::mutex InferKnowledgeBehaviour::prolog_mutex;
bool InferKnowledgeBehaviour::is_prolog_initialized= false;
std::unordered_set<std::string> InferKnowledgeBehaviour::caching_discovered_facts;
std::unordered_set<std::string> InferKnowledgeBehaviour::caching_emitted_inferences;

// Setting up the constructor
InferKnowledgeBehaviour::InferKnowledgeBehaviour(
    const std::string& name,
    const BT::NodeConfig& conf,
    const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, conf), node_(params.nh) 
{

    /* Initialize the enviroment to use Prolog rules in '.pl' file, based on the ontology in '.owl' file
    Steps:
        1) Read the relative path of the files and convert it in absolute paths
        2) Initialize SWI-Prolog environment (only once)
        3) Load the '.pl' file via consult/1
        4) Load the '.owl' file
    */

    // Exclusive access to the Prolog Environment
    std::lock_guard<std::mutex> lock(this->prolog_mutex);
    
    // Initialization has to be executed only once
    if (is_prolog_initialized)  return;

    // ----- Step 1) Read the relative path of the files and convert it in absolute -----

    // Read relative file paths from the blackboard
    this->getInput("prolog_file", this->pl_file_name);
    this->getInput("ontology_file", this->owl_file_name);

    // Build the absolute paths for '.pl' and '.owl' files
    std::string pkg_share= ament_index_cpp::get_package_share_directory("tiago_the_explorer");
    std::string pl_full_path= pkg_share + "/" + this->pl_file_name;
    std::string owl_full_path= pkg_share + "/" + this->owl_file_name;
    

    // ----- Step 2) Initialize Prolog environment (<=> is not already initialised) -----
    if(!PL_is_initialised(nullptr, nullptr)){
        
        // Define the parameters to provide to initialize function -> 'static'= remain valid for the entire duration of the program 
        static char arg0[]= "swipl";
        static char arg1[] = "--quiet"; //(optional)=> hides Prolog startup banner
        static char arg2[]= "--signals=false"; //=>avoids interfering with 'Ctrl-C' in ROS2
        static char* av[]= {arg0, arg1, arg2, nullptr};
        int ac= 3;

        // Initialize the Prolog environment and verify if the setup has been successfully completed
        if(!PL_initialise(ac, av)){
            RCLCPP_ERROR(node_->get_logger(), "Could not enable Prolog use");
            return;
        }
    }

    // Attach current thread to Prolog engine (needed with MultiThreadedExecutor)
    if(PL_thread_self()==-1) {
        PL_thread_attach_engine(nullptr);
    }

    // ------ Step 3) Load the '.pl' file via consult/1 ------
    
    // Open a foreign frame -> allocates a temporary memory space for the predicates
    fid_t fid= PL_open_foreign_frame();

    // Create the command for the predicate consult/1 = specific function of Prolog that loads the rules in '.pl' runtime
    predicate_t consult_predicate_ptr= PL_predicate("consult", 1, "user"); //"user"= default module in which Prolog places built-in predicates and all the rules loaded from '.pl' file once

    // Allocate an "empty box" in Prolog's memory space and return the reference 
    term_t arg= PL_new_term_ref();
    
    // Fill the previous "empty box" with the path to the '.pl' file
    int is_fill_ok= PL_put_atom_chars(arg, pl_full_path.c_str());

    // Execute the predicate consult/1 => equivalent to the command "?consult('<filename>.pl')."
    int is_call_ok= is_fill_ok ? PL_call_predicate(nullptr, PL_Q_NORMAL, consult_predicate_ptr, arg) : 0;
    
    // Close the foreign frame before returning 
    PL_discard_foreign_frame(fid);

    // Check if the process has been completed correctly
    if(!is_call_ok){
        RCLCPP_ERROR(node_->get_logger(), "Unable to load the Prolog file: %s", pl_full_path.c_str());
        return;
    }

    // HERE: Prolog rules correctly loaded!
    RCLCPP_INFO(node_->get_logger(), "Loaded Prolog rules from: %s", pl_full_path.c_str());

    // ------ Step 4) Load the '.owl' file, by extracting the path from the Input port of the blackboard ------
    if(!this->loadOntologyFromOwl(owl_full_path)) {
        return; //=> HERE: Error!
    }
    
    // HERE: initialization of '.pl' and '.owl' completed 
    this->is_prolog_initialized= true;
}


// Setting up the ports
BT::PortsList InferKnowledgeBehaviour::providedPorts()
{
    return {
        /* input: 
          - scene_symbols (msg Fluent) -> list of the base predicates discovered by tiago during the exploration, obtained from CalculateSymbolValuesBehaviour
          - ontology_file (String) -> default="ontology/tiago_environment.owl"
          - prolog_file   (String) -> default="prolog/inference_rules.pl"
        output: 
          - inferred_symbols (msg Fluent) -> complex predicates formulated by using the base ones => ready to be passed to UpdateKBBehaviour
        */
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols"),
        BT::InputPort<std::string>("ontology_file", "ontology/tiago_environment.owl", "OWL path relative to package share"),
        BT::InputPort<std::string>("prolog_file", "prolog/inference_rules.pl", "Prolog path relative to package share"),
        BT::OutputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("inferred_symbols")
    };
}

/* tick() method
    Steps:
        0) Get the exclusive access to Prolog resources
        1) Read the base predicates observed from Tiago
        2) Iterate through the new predicates observed
        3) Check if the fact was never seen
            - never seen => insert it into Prolog's dynamic memory
            - already seen => discard it
        4) Identify the Prolog's rules defined for the environment
        5) Query each inferred predicate defined in the '.pl' file
        6) Convert the results obtained in Fluent messages
        7) Write the result obtain on the blackboard
*/
BT::NodeStatus InferKnowledgeBehaviour::tick()
{
    // ---- Step 0) Exclusive assess to the shared resources ----
    
    // Get the lock for exclusive access
    std::lock_guard<std::mutex> lock(prolog_mutex);

    // Check that the Prolog environment has already been initialized (Safety-Check)
    if (!is_prolog_initialized) {
        RCLCPP_ERROR(this->node_->get_logger(), "Prolog engine is not initialized");
        return BT::NodeStatus::FAILURE;
    }

    // Attach the current ROS2 thread to Prolog if is not already attached
    if (PL_thread_self()==-1)
        PL_thread_attach_engine(nullptr);

    
    // ---- Step 1) Read the base predicated observed from the blackboard ----
    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;
    
    if (!this->getInput("scene_symbols", scene_symbols)){
        RCLCPP_WARN(this->node_->get_logger(), "Could not read 'scene_symbols' from blackboard");
        return BT::NodeStatus::FAILURE;
    }


    // ---- Step 2) Iterate for each predicate observed ----
    for (const auto &predicate : scene_symbols) {
        
        // Filter only for the base properties defined: on, leftOf and rightOf (Safety-check)
        if((predicate.name!="on" && predicate.name!="leftOf" && predicate.name!="rightOf") || predicate.params.empty()) continue;
        
        // Extract the first and the second argument of the current predicate (form predicate(arg1)=arg2) + Safety-check
        const std::string& arg1= predicate.params[0].value;
        const std::string& arg2= predicate.value;
        if (arg1.empty() || arg2.empty())   continue;
        
        // Create a unique key to identify the current predicate discovered -> e.g.: "on(coke_can,table)"
        std::string key= predicate.name+"(" + arg1 + "," + arg2 + ")";


        // ---- Step 3) Assert into Prolog the new facts ----

        // Assert into Prolog <=> this exact base fact was never asserted before
        if(caching_discovered_facts.find(key)==caching_discovered_facts.end()) { 

            // HERE: key not found in the buffer of the facts discovered => insert it into the Prolog's memory
            if(InsertBinaryFact(predicate.name, arg1, arg2)){
                // Insert the unique key of the global list => from now on = already seen
                caching_discovered_facts.insert(key);
                RCLCPP_DEBUG(this->node_->get_logger(), "Asserted base fact: %s", key.c_str());
            }
        }
    }


    // ---- Step 4) Identify the Prolog's rules defined for the environment ----
    
    // Define a structure to identify a specification of a Prolog's fact created
    struct PredicateSpec {
        std::string name;
        int arity;
    };

    // Define the lists of every possible rules that can be discovered from the Agent (=defined in '.pl')
    const std::vector<PredicateSpec> rules_to_query= {
        {"positionedDirectlyOnFloor", 1},
        {"inferredLeftOf",            2},
        {"inferredRightOf",           2},
        {"supportedBy",               2},
        {"beverageOnSupport",         2},
        {"containerOnSupport",        2},
        {"nextToOnSupport",           3}
    };


    // ---- Step 5) Query for each predicate defined and analysed the results ----

    // Define a vector in which store the facts inferred from Tiago
    std::vector<robot_swiss_knife_msgs::msg::Fluent> inferred_symbols;

    // Iterate through all the rules defined
    for(const auto &rule : rules_to_query) {

        // Query the predicate using the current rule and collect its solutions
        auto solutions= queryPredicate(rule.name, rule.arity);

        // Iterate through each solution obtain by the query
        for(const auto &solution : solutions) {
            
            // Create a unique key to identify the current result discovered by the query, e.g.: "supportedBy(coke_can,table)"
            std::string key= rule.name + "(";
            for(size_t i=0; i<solution.size(); ++i) {
                if(i>0) key += ",";
                key+= solution[i];
            }
            key+= ")";

            // Skip if this exact inference was already emitted in a previous tick
            if (!caching_emitted_inferences.insert(key).second) continue;


            // ---- Step 6) Convert the results obtained in Fluent messages to send it to UpdateKB service ----

            // Convert from Prolog to a ROS2 Fluent msg
            robot_swiss_knife_msgs::msg::Fluent inferred_fluent;
            inferred_fluent.name= rule.name;

            // Arity=1 => params= [solution[0]], value="true"
            if(rule.arity==1){
                robot_swiss_knife_msgs::msg::KnowledgeItem item;
                item.name= "Object";
                item.value= solution[0];
                inferred_fluent.params.push_back(item); //in this case => unique
                inferred_fluent.value= "true";
            }else{
                // Arity=2 or more => params= [solution[0], ..., solution[arity-2]], value=solution[arity-1]
                for (int i=0; i<rule.arity-1; ++i) {
                    robot_swiss_knife_msgs::msg::KnowledgeItem item;
                    item.name= "Object";
                    item.value= solution[i];
                    inferred_fluent.params.push_back(item);
                }
                inferred_fluent.value= solution[rule.arity-1];
            }

            // Save the new result found on the dedicated vector
            inferred_symbols.push_back(std::move(inferred_fluent));
            RCLCPP_INFO(this->node_->get_logger(), "Inferred new knowledge: %s", key.c_str());
        }
    }

    // ---- Step 7) Publish output to blackboard only if new inferences were found ----
    if (inferred_symbols.empty()){
        RCLCPP_DEBUG(this->node_->get_logger(), "No new inferences were found");
        return BT::NodeStatus::FAILURE;
    }else{

        // Publish the results on the blackboard => UpdateKB behavior will read them from that port
        this->setOutput("inferred_symbols", inferred_symbols);
        return BT::NodeStatus::SUCCESS;
    }
}


// -------------------------------- UTILITY FUNCTIONS --------------------------------

/* Extract the local name to the '.owl' file  
    An attribute IRI of tinyxml2 has always '#' before the effective name, e.g:
        <SubClassOf>
            <Class IRI="#Soda"/>
            <Class IRI="#Beverage"/>
        </SubClassOf> 
    => we need to "clean" the strings read from '.owl' file before passing to Prolog    */
std::string InferKnowledgeBehaviour::extractLocalName(const char *iri){
    
    // Check if iri is null => return the empty string
    if(iri==nullptr) return "";

    // Convert iri from char[] to string
    std::string local_name(iri);

    // Search the char '#' into the string and if found => return the substring that starts from the next char
    size_t pos_char= local_name.rfind('#');
    if(pos_char != std::string::npos){
        return local_name.substr(pos_char+1);
    }
    else{ //=> '#' not found => search '/'
        pos_char= local_name.rfind('/');
        if(pos_char != std::string::npos)
            return local_name.substr(pos_char+1);
        else //=> even '/' not found => return the original string
            return local_name;
    }
}

/* Insert a new fact from the ontology to the dynamic memory of Prolog, which is composed by two params
    Insert something as a Prolog predicate by using the function assertz/1 => ?assertz(subclass_of('Soda', 'Beverage')).

    Function used to insert a new fact, based on the bases:
        - subclass_of
        - class_assertion
        - inverse_property
        - on
        - leftOf
        - rightOf

    Note: necessary use the functor = type used to represent the compound term of prolog = pair <name of fact> + <# of params>
*/
bool InferKnowledgeBehaviour::InsertBinaryFact(
    const std::string &base_rule_name, //name of the base rule to analyze
    const std::string &arg1, //first element = obj_a
    const std::string &arg2 //second element = obj_b
){
    // Open a foreign frame -> allocates a temporary memory space for the predicates
    fid_t fid= PL_open_foreign_frame();

    // Convert arg1 and arg2 into two Prolog terms and atoms
    term_t term_arg1= PL_new_term_ref(); 
    term_t term_arg2= PL_new_term_ref();
    int is_ok1= PL_put_atom_chars(term_arg1, arg1.c_str());
    int is_ok2= PL_put_atom_chars(term_arg2, arg2.c_str());

    // Create the binary predicate base_rule_name/2 
    atom_t base_rule_atom= PL_new_atom(base_rule_name.c_str());
    functor_t base_rule_functor= PL_new_functor(base_rule_atom, 2); //=> define the functor intially empty = "fact(_,_)"

    // Assemble the compound term (=functor) -> fact= base_rule(arg1, arg2)
    term_t fact= PL_new_term_ref();
    int is_ok_fact= (is_ok1 && is_ok2) ? PL_cons_functor(fact, base_rule_functor, term_arg1, term_arg2) : 0; //=> fill the functor with the two args = "fact(arg1,arg2)"

    // Call assertz(fact) to store the fact in the KB of Prolog (='user')
    predicate_t assertz_predicate= PL_predicate("assertz", 1, "user");
    int result= is_ok_fact ? PL_call_predicate(nullptr, PL_Q_NORMAL, assertz_predicate, fact) : 0;

    // Free the atom reference and the foreign frame before returning
    PL_unregister_atom(base_rule_atom);
    PL_discard_foreign_frame(fid);

    // Returns the result of the operation
    return result!=0;
}

/* Extract the XML blocks into 'tiago_environment.owl' using TinyXML-2 for using them in Prolog

    TinyXML-2 manages the file as a tree of interconnected tags => steps:
        1) Open the file and do the parsing
        2) Retrieve the root tag
        3) Iterate through all direct child tags of the root
        4) Map the 3 relevant OWL tags into Prolog binary facts:
           A- <SubClassOf>               -> subclass_of(SubClass, SuperClass)
           B- <ClassAssertion>           -> class_assertion(Individual, Class)
           C- <InverseObjectProperties>  -> inverse_property(Property 1, Property 2)

    Functions to use:
        - FirstChildElement("<tag name>"): return the first child found from the tag provided
        - NextSiblingElement("<tag name>"): return the next sibiling found from the tag provided
        - Attribute("IRI"): reads the string value of the IRI="..." attribute (returns nullptr if the attribute does not exist)
*/
bool InferKnowledgeBehaviour::loadOntologyFromOwl(const std::string &owl_path){

    // --- Step 1) Open the file '.owl' ---
    tinyxml2::XMLDocument doc;
    if(doc.LoadFile(owl_path.c_str()) != tinyxml2::XML_SUCCESS) {
        RCLCPP_ERROR(this->node_->get_logger(), "Failed to load OWL ontology: %s", owl_path.c_str());
        return false;
    }

    // --- Step 2) Get the root <Ontology> element ---
    tinyxml2::XMLElement* root= doc.FirstChildElement("Ontology");
    if(root==nullptr){
        RCLCPP_ERROR(this->node_->get_logger(), "Missing <Ontology> root tag in: %s", owl_path.c_str());
        return false;
    }

    // Define the counters to verify at runtime how many facts were actually loaded
    int subclass_count= 0;
    int assertion_count= 0;
    int inverse_count= 0;

    // --- Step 3) Iterate through all direct child tags of <Ontology> ---
    for(tinyxml2::XMLElement* elem= root->FirstChildElement(); elem!=nullptr; elem= elem->NextSiblingElement()){
        
        // Extract the name of the current child of the root
        std::string tag= elem->Name();

        // Format A: <SubClassOf><Class IRI="#Sub"/><Class IRI="#Super"/></SubClassOf>
        if(tag=="SubClassOf") {

            // Extract the first child of the current child of the root = first <Class> element (sub)
            tinyxml2::XMLElement* sub_el= elem->FirstChildElement("Class");

            // Extract the sibiling of the child extracted before = second <Class> element (super)
            tinyxml2::XMLElement* sup_el= (sub_el!=nullptr) ? sub_el->NextSiblingElement("Class") : nullptr;

            // Check if both the tags needed exist => extract the corrisponding attributes "IRI"
            if (sub_el!=nullptr && sup_el!=nullptr) {
                std::string sub = extractLocalName(sub_el->Attribute("IRI"));
                std::string sup = extractLocalName(sup_el->Attribute("IRI"));

                // Insert the predicate subclass_of(sub,sup) on Prolog memory (using InsertBinaryFact)
                if (!sub.empty() && !sup.empty() && InsertBinaryFact("subclass_of", sub, sup)) {
                    
                    // Insertion successful => increment the counter
                    ++subclass_count;
                }
            }
        }
        // Format B: <ClassAssertion><Class IRI="#Cls"/><NamedIndividual IRI="#Ind"/></ClassAssertion>
        else if(tag=="ClassAssertion") {

            // Extract the first child of the current child of the root "Class" = first <Class> element (Class name)
            tinyxml2::XMLElement* cls_el = elem->FirstChildElement("Class");
            
            // Extract the first child oof the current child of the root "NamedIndividual" = second <NamedIndividual> element (Individual)
            tinyxml2::XMLElement* ind_el = elem->FirstChildElement("NamedIndividual");
            
            // Check if both the tags needed exist => extract the corrisponding attributes "IRI"
            if (cls_el!=nullptr && ind_el!=nullptr) {
                std::string cls= extractLocalName(cls_el->Attribute("IRI"));
                std::string ind= extractLocalName(ind_el->Attribute("IRI"));

                // Insert the predicate class_assertion(Individual, Class) on Prolog memory (using InsertBinaryFact) 
                if (!cls.empty() && !ind.empty() && InsertBinaryFact("class_assertion", ind, cls)) {
                    
                    // Insertion successful => increment the counter
                    ++assertion_count;
                }
            }
        }
        // Format C: <InverseObjectProperties><ObjectProperty IRI="#P1"/><ObjectProperty IRI="#P2"/></InverseObjectProperties>
        else if (tag == "InverseObjectProperties") {
            
            // Extract the first child of the current child of the root = first <ObjectProperty> element (Property 1)
            tinyxml2::XMLElement* p1_el= elem->FirstChildElement("ObjectProperty");

            // Extract the sibiling of the child extracted before = second <ObjectProperty> element (Property 2)
            tinyxml2::XMLElement* p2_el= (p1_el != nullptr) ? p1_el->NextSiblingElement("ObjectProperty") : nullptr;

            // Check if both the tags needed exist => extract the corrisponding attributes "IRI"
            if (p1_el!=nullptr && p2_el!=nullptr) {
                std::string p1 = extractLocalName(p1_el->Attribute("IRI"));
                std::string p2 = extractLocalName(p2_el->Attribute("IRI"));

                // Insert the predicate inverse_property(P1, P2) on Prolog memory (using InsertBinaryFact) 
                if (!p1.empty() && !p2.empty() && InsertBinaryFact("inverse_property", p1, p2)) {
                    
                    // Insertion successful => increment the counter
                    ++inverse_count;
                }
            }
        }
    }
    // HERE: Predicates loaded successfully from the '.owl' file!
    RCLCPP_INFO(this->node_->get_logger(),"Loaded OWL ontology (%s): %d SubClassOf, %d ClassAssertion, %d InverseObjectProperties",owl_path.c_str(), subclass_count, assertion_count, inverse_count);

    return true;
}

/* Create a Query for Prolog => equivalent in C++ of opening the Prolog terminal and typing a query
    Loop through all the solutions found by using PL_next_solution(...) -> equivalent to press ';' in the terminal    

    Returns a list of tuples std::vector<std::vector<std::string>>
        - internal vector: single solution -> e.g.: {"coke_can","table"}
        - external vector: collects all the solutions found in the query -> e.g.: {{"coke_can", "table"},{"bowl", "table"}}
*/
std::vector<std::vector<std::string>> InferKnowledgeBehaviour::queryPredicate(const std::string &predicate_name, int arity)
{  
    // Initialize the list of tuples resulting from the query
    std::vector<std::vector<std::string>> list_results;
    
    // Check if the number of params of the query are >0 (Safety-check)
    if(arity<=0)   return list_results;

    // Open a foreign frame -> allocates a temporary memory space for the predicates
    fid_t fid = PL_open_foreign_frame();

    // Locate the predicate predicate_name/arity and allocate N=arity empty variables in a row
    predicate_t pred= PL_predicate(predicate_name.c_str(), arity, "user");
    term_t args= PL_new_term_refs(arity);

    // Open a query cursor (NB: does not execute the query yet)
    qid_t qid= PL_open_query(nullptr, PL_Q_NORMAL, pred, args);
    
    // Check if the query cursor has been opened successfully (Safety-check)
    if(qid==0){
        PL_discard_foreign_frame(fid);
        return list_results;
    }

    // External loop => list of solutions found
    // Iterate through every solution (like pressing ';' repeatedly in the Prolog console)
    while(PL_next_solution(qid)){ //next_solution() => return the solution found after press ';' (if exists)

        // Initializate the internal vector to store the current solution found and reserve space for N=arity params
        std::vector<std::string> solution;
        solution.reserve(arity);

        bool all_atoms = true;

        // Internal loop => arguments of the current solution
        // Iterate through every parameters of the current solutions
        for(int i=0; i<arity; ++i) {

            // Get the argument args+i and check if it has an atom (e.g.: coke_can) -> if found, store it in &atom_str
            char* atom_str = nullptr; //NB: SWI-Prolog C++ API requires char*, not const char*
            if (PL_get_atom_chars(args + i, &atom_str) && atom_str!=nullptr){
                
                // Take the text pointed by atom_str and convert it into an str, then append it to the end of solution
                solution.emplace_back(atom_str);
            
            }else{ 
                // HERE: atom does not exist!
                all_atoms = false;
                break;
            }
        }

        // Check if all the atoms of the solutions are read correctly => save solution inside the final list
        if (all_atoms)
            list_results.push_back(std::move(solution));
    }

    // Close the query cursor and discard the foreign frame
    PL_close_query(qid);
    PL_discard_foreign_frame(fid);

    return list_results;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(InferKnowledgeBehaviour, "InferKnowledgeBehaviour");