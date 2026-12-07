#include "menuTree.h"

bool hasChildWithKey(MenuNode *node, char key);

MenuNode* create_node(const char* title, char key, int id) {
    MenuNode *node = (MenuNode*)malloc(sizeof(MenuNode));
    if (node == nullptr) {
        return nullptr;
    }

    // Inicializa los punteros a nullptr
    memset(node->children, 0, sizeof(node->children));

    // Copia el título de manera segura
    strncpy(node->title, title, sizeof(node->title) - 1);
    node->title[sizeof(node->title) - 1] = '\0';  // Asegurar terminación de cadena

    node->key = key;
    node->parent = nullptr;
    node->child_count = 0;
    node->id = id;  // Inicializar el ID en 0

    return node;
}

// Agregar hijo con tecla de acceso
void add_child(MenuNode *parent, MenuNode *child) {
    if (parent == nullptr || child == nullptr) {
        writeSerialComln(String("Error: Invalid parent or child node"));
        return;
    }

    // Verificar si ya existe un hijo con la misma tecla
    if (hasChildWithKey(parent, child->key)) {
        writeSerialComln(String("Error: Child with this key already exists"));
        return;
    }

    // Buscar un espacio disponible en el array de hijos
    if (parent->child_count < MAX_CHILDREN) {
        int i = 0;
        while (i < MAX_CHILDREN && parent->children[i] != nullptr) {
            i++;
        }

        // Asegurarse de que no se excede el límite
        if (i < MAX_CHILDREN) {
            parent->children[i] = child;
            child->parent = parent;  // Se asigna el nodo padre
            parent->child_count++;
        } else {
            writeSerialComln(String("Error: No space available for new child"));
        }
    }
}

MenuNode* menuInit() {
    MenuNode* root = create_node("Bienvenido al menu de configuracion", 'a',0);
    if (root == nullptr) {
        writeSerialComln(String("Error: Failed to create root node"));
        return nullptr;
    }

    MenuNode* child1 = create_node("Entradas analogicas", '1',1);
    add_child(root, child1);
    MenuNode* child2 = create_node("Configuracion de WiFi", '2',2);
    add_child(root, child2);

        MenuNode* child4 = create_node("Entre SSID", '1',3);
        add_child(child2, child4);

        MenuNode* child3 = create_node("Entre constraseña", '2',4);
        add_child(child2, child3);

        MenuNode* child33 = create_node("Conectar a WiFi", '3',33);
        add_child(child2, child33);
    MenuNode* child5 = create_node("Configuracion manual", '3',5);
    add_child(root, child5);

        MenuNode* child8 = create_node("Modificar corriente", '1',8);
        add_child(child5, child8);

        MenuNode* child9 = create_node("Modificar frecuencia del PWM", '2',9);
        add_child(child5, child9);

        MenuNode* child10 = create_node("Modificar el valor maximo de duty cycle", '3',10);
        add_child(child5, child10);

        MenuNode* child11 = create_node("Modificar el valor maximo de corriente", '4',11);
        add_child(child5, child11);

        MenuNode* child46 = create_node("Carga 5: cargas 2 y 3 en paralelo (activar/desactivar)", '5',46);
        add_child(child5, child46);

        MenuNode* child47 = create_node("Protecciones: ver estado y resetear", '6',47);
        add_child(child5, child47);


    MenuNode* child6 = create_node("Envio de datos", '4',6);
    add_child(root, child6);

        MenuNode* child7 = create_node("Modo de funcionamiento", '1',7);
        add_child(child6, child7);

        MenuNode* child44 = create_node("Activar sensor", '2',44);
        add_child(child6, child44);


        //


//        MenuNode* child7 = create_node("Cambiar modo de funcionamiento", '1',7);
//        add_child(child6, child7);


    MenuNode* child12 = create_node("Fecha y hora", '5',12);
    add_child(root, child12);

        MenuNode* child24 = create_node("Ver fecha", '1',24);
        add_child(child12, child24);

        MenuNode* child25 = create_node("Modificar fecha", '2',25);
        add_child(child12, child25);


    MenuNode* child13 = create_node("Curva de carga", '6',13);
    add_child(root, child13);

        MenuNode* child14 = create_node("Crear curva de carga", '1',14);
        add_child(child13, child14);

            MenuNode* child18 = create_node("Crear curva", '1',18);
            add_child(child14, child18);

            MenuNode* child19 = create_node("Settear limites", '2',19);
            add_child(child14, child19);

            MenuNode* child20 = create_node("Agregar punto a la curva", '3',20);
            add_child(child14, child20);







        MenuNode* child15 = create_node("Ver curvas", '2',15);
        add_child(child13, child15);


        MenuNode* child16 = create_node("Asociar curva a un pin", '3',16);
        add_child(child13, child16);

        MenuNode* child21 = create_node("Activar / Desactivar modo curva ", '4',21);
        add_child(child13, child21);

        MenuNode* child22 = create_node("Guardar curva en flash", '5',22);
        add_child(child13, child22);

        MenuNode* child23 = create_node("Cargar curva de la flash", '6',23);
        add_child(child13, child23);

        MenuNode* child26 = create_node("Ver curvas asociadas a pines", '7',26);
        add_child(child13, child26);

        MenuNode* child28 = create_node("Eliminar curva", '8',28);
        add_child(child13, child28);

        MenuNode* child29 = create_node("Eliminar curva de la flash", '9',29);
        add_child(child13, child29);


        MenuNode* child27 = create_node("Configuracion del PID", '7',27);
        add_child(root, child27);

            MenuNode* child30 = create_node("Cambiar modo de control(PID/NONE)", '1',30);
            add_child(child27, child30);

            MenuNode* child31 = create_node("Resetear parametros del PID", '2',31);
            add_child(child27, child31);

            MenuNode* child32 = create_node("Modificar parametros del PID", '3',32);
            add_child(child27, child32);
            
            MenuNode* child34 = create_node("Habilitar/Desabilitar feedforward", '4',34);
            add_child(child27, child34);

            MenuNode* child35 = create_node("Cambiar variable a establizar", '5',35);
            add_child(child27, child35);

        MenuNode* child36 = create_node("Identificacion y calibracion", '8',36);
        add_child(root, child36);

            MenuNode* child38 = create_node("Identificar canal", '1',38);
            add_child(child36, child38);

            MenuNode* child45 = create_node("Borrar identificacion", '2',45);
            add_child(child36, child45);


            MenuNode* child39 = create_node("Calibracion absoluta", '3',39);
            add_child(child36, child39);

                MenuNode* child40 = create_node("Calibracion absoluta", '1',40);
                add_child(child39, child40);

            MenuNode* child41 = create_node("Calibracion relativa", '4',41);
            add_child(child36, child41);

            MenuNode* child42 = create_node("Activar / Desactivar calibracion", '5',42);
            add_child(child36, child42); 
                MenuNode* child43 = create_node("Activar / Desactivar calibracion", '1',43);
                add_child(child42, child43); 


    return root;
}



void menuUpdate(char caracter, MenuNode **current) {
    if (current == nullptr || *current == nullptr) {  
        return;  // Verifica que 'current' y '*current' no sean nulos
    }

    if (caracter == GO_BACK && (*current)->parent) {  // Si es GO_BACK, sube al nodo padre
        *current = (*current)->parent;
    } else {
        // Buscar si el carácter ingresado corresponde a un hijo
        for (int i = 0; i < (*current)->child_count; i++) {
            if ((*current)->children[i] != nullptr && (*current)->children[i]->key == caracter) {
                *current = (*current)->children[i];  // Cambia al nodo hijo
                return;
            }
        }
    }
}
void printNode(MenuNode *node) {
    if (node == nullptr) {
        return;
    }

    // Imprime el título del nodo padre
    writeSerialComln(String(node->title));

    // Imprime los hijos con su respectiva clave y título
    for (int i = 0; i < node->child_count; i++) {
        if (node->children[i] != nullptr) {
            writeSerialComln(String("\t") + String(node->children[i]->key) + " -> " + String(node->children[i]->title));

        }
    }
}



void printFullMenu(MenuNode *root) {
    if (root == nullptr) {
        return;
    }

    std::queue<std::pair<MenuNode*, int>> q;  // Cola para BFS (nodo, nivel)
    q.push({root, 0});

    while (!q.empty()) {
        MenuNode* current = q.front().first;
        int level = q.front().second;
        q.pop();

        // Imprime la indentación según el nivel del nodo
        for (int i = 0; i < level; i++) {
            writeSerialCom(String("\t"));
        }

        // Imprime el nodo actual
        writeSerialComln(String(current->title));

        // Agrega los hijos a la cola con el siguiente nivel
        for (int i = 0; i < current->child_count; i++) {
            if (current->children[i] != nullptr) {
                q.push({current->children[i], level + 1});
            }
        }
    }
}


bool hasChildWithKey(MenuNode *node, char key) {
    if (node == nullptr) {
        return false;
    }

    // Verifica todos los hijos directos del nodo
    for (int i = 0; i < node->child_count; i++) {
        if (node->children[i] != nullptr && node->children[i]->key == key) {
            return true;
        }
    }

    return false;
}

void freeMenu(MenuNode *node) {
    if (node == nullptr) {
        return;  // Si el nodo es nulo, no hace nada
    }

    // Libera los nodos hijos recursivamente
    for (int i = 0; i < node->child_count; i++) {
        if (node->children[i] != nullptr) {
            freeMenu(node->children[i]);  // Llamada recursiva
        }
    }

    // Después de liberar los hijos, libera el nodo actual
    free(node);
}

char* get_title(MenuNode* menu){
    if(menu == nullptr){
        return nullptr;
    }
    return menu->title;
}

