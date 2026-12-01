// =================================================================================================================
//  Intelligent Warehouse Robot & Automated Order Fulfillment System
//  Data Structures Project - Muhammad Hassaan (25F-0648),Talha Ahmed (25F-0717),Hasaan Saqib (25F-0618)
// =================================================================================================================


#include <iostream>
#include <fstream>
#include <string>
#include <cstdlib>
#include <iomanip>
using namespace std;

const double SAFETY_RESERVE = 10.0;   // robot never plans below this battery %
const double CHARGE_LIMIT = 20.0;   // below this a robot must go charge
const int    INF = 1000000000;

// =====================================================================
//  SMALL HELPERS (input checking)
// =====================================================================

string toUpper(string s)
{
    for (int i = 0; i < (int)s.size(); i++)
        if (s[i] >= 'a' && s[i] <= 'z')
            s[i] = s[i] - 'a' + 'A';
    return s;
}

string trim(const string& s)
{
    int a = 0, b = (int)s.size() - 1;
    while (a <= b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) a++;
    while (b >= a && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r')) b--;
    return s.substr(a, b - a + 1);
}

bool allDigits(const string& s)
{
    if (s.empty()) return false;
    for (int i = 0; i < (int)s.size(); i++)
        if (s[i] < '0' || s[i] > '9') return false;
    return true;
}

// checks ids like L01, P05, RK10, RB03, O101, C01, CU07
bool validId(const string& s, const string& prefix, int digits)
{
    if ((int)s.size() != (int)prefix.size() + digits) return false;
    if (s.substr(0, prefix.size()) != prefix) return false;
    return allDigits(s.substr(prefix.size()));
}

string readLine(const string& msg)
{
    cout << msg;
    string s;
    if (!getline(cin, s))
    {
        cout << "\nInput ended. Exiting.\n";
        exit(0);
    }
    return trim(s);
}

int readInt(const string& msg, int lo, int hi)
{
    while (true)
    {
        string s = readLine(msg);
        if (allDigits(s) && s.size() < 9)
        {
            int x = atoi(s.c_str());
            if (x >= lo && x <= hi) return x;
        }
        cout << "  Please enter a whole number from " << lo << " to " << hi << ".\n";
    }
}

double readDouble(const string& msg, double lo, double hi)
{
    while (true)
    {
        string s = readLine(msg);
        char* end = NULL;
        double x = strtod(s.c_str(), &end);
        if (!s.empty() && *end == '\0' && x >= lo && x <= hi) return x;
        cout << "  Please enter a number from " << lo << " to " << hi << ".\n";
    }
}

string readId(const string& msg, const string& prefix, int digits)
{
    while (true)
    {
        string s = toUpper(readLine(msg));
        if (validId(s, prefix, digits)) return s;
        cout << "  Invalid ID. Format must be " << prefix << string(digits, '#') << ".\n";
    }
}

// battery used on one leg: heavier load drains faster
double legBattery(int distance, double rate, double carried, double capacity)
{
    if (distance <= 0) return 0.0;
    return distance * rate * (1.0 + 0.5 * (carried / capacity));
}

// =====================================================================
//  MODULE 1 : WAREHOUSE LAYOUT  (adjacency list graph, BFS, Dijkstra)
// =====================================================================

struct Edge
{
    int to;
    int dist;
    bool blocked;
    Edge* next;
};

struct Location
{
    string id, type, name;
    Edge* head;
};

class Graph
{
public:
    Location* v;
    int n, cap;

    Graph()
    {
        cap = 8;
        n = 0;
        v = new Location[cap];
    }

    ~Graph()
    {
        for (int i = 0; i < n; i++)
        {
            Edge* e = v[i].head;
            while (e)
            {
                Edge* t = e;
                e = e->next;
                delete t;
            }
        }
        delete[] v;
    }

    int find(const string& id) const
    {
        for (int i = 0; i < n; i++)
            if (v[i].id == id) return i;
        return -1;
    }

    bool addLocation(const string& id, const string& type, const string& name)
    {
        if (find(id) != -1) return false;
        if (n == cap)                       // grow the array by hand
        {
            Location* bigger = new Location[cap * 2];
            for (int i = 0; i < n; i++) bigger[i] = v[i];
            delete[] v;
            v = bigger;
            cap *= 2;
        }
        v[n].id = id;
        v[n].type = type;
        v[n].name = name;
        v[n].head = NULL;
        n++;
        return true;
    }

    Edge* getEdge(int a, int b) const
    {
        for (Edge* e = v[a].head; e; e = e->next)
            if (e->to == b) return e;
        return NULL;
    }

    bool addPathway(int a, int b, int d, bool blocked)
    {
        if (a < 0 || b < 0 || a == b || getEdge(a, b)) return false;
        Edge* e1 = new Edge;
        e1->to = b; e1->dist = d; e1->blocked = blocked; e1->next = v[a].head;
        v[a].head = e1;
        Edge* e2 = new Edge;
        e2->to = a; e2->dist = d; e2->blocked = blocked; e2->next = v[b].head;
        v[b].head = e2;
        return true;
    }

    void setBlocked(int a, int b, bool val)
    {
        Edge* e1 = getEdge(a, b);
        Edge* e2 = getEdge(b, a);
        if (e1) e1->blocked = val;
        if (e2) e2->blocked = val;
    }

    // BFS over OPEN pathways only
    bool reachable(int s, int t) const
    {
        if (s < 0 || t < 0) return false;
        bool* seen = new bool[n];
        int* q = new int[n];
        for (int i = 0; i < n; i++) seen[i] = false;
        int front = 0, back = 0;
        q[back++] = s;
        seen[s] = true;
        bool found = false;
        while (front < back)
        {
            int u = q[front++];
            if (u == t) { found = true; break; }
            for (Edge* e = v[u].head; e; e = e->next)
                if (!e->blocked && !seen[e->to])
                {
                    seen[e->to] = true;
                    q[back++] = e->to;
                }
        }
        delete[] seen;
        delete[] q;
        return found;
    }

    // Dijkstra. Ties: shorter distance -> fewer locations -> smaller Location ID
    void dijkstra(int s, int* dist, int* prev) const
    {
        int* hops = new int[n];
        bool* done = new bool[n];
        for (int i = 0; i < n; i++)
        {
            dist[i] = INF; prev[i] = -1; hops[i] = INF; done[i] = false;
        }
        dist[s] = 0;
        hops[s] = 0;

        for (int k = 0; k < n; k++)
        {
            int u = -1;
            for (int i = 0; i < n; i++)
            {
                if (done[i] || dist[i] == INF) continue;
                if (u == -1 || dist[i] < dist[u] ||
                    (dist[i] == dist[u] && hops[i] < hops[u]) ||
                    (dist[i] == dist[u] && hops[i] == hops[u] && v[i].id < v[u].id))
                    u = i;
            }
            if (u == -1) break;
            done[u] = true;

            for (Edge* e = v[u].head; e; e = e->next)
            {
                if (e->blocked || done[e->to]) continue;
                int w = e->to;
                int nd = dist[u] + e->dist;
                int nh = hops[u] + 1;
                bool better = nd < dist[w] ||
                    (nd == dist[w] && nh < hops[w]) ||
                    (nd == dist[w] && nh == hops[w] && prev[w] != -1 && v[u].id < v[prev[w]].id);
                if (better)
                {
                    dist[w] = nd;
                    hops[w] = nh;
                    prev[w] = u;
                }
            }
        }
        delete[] hops;
        delete[] done;
    }

    // shortest distance between two locations, -1 if no route
    int distance(int s, int t) const
    {
        if (s < 0 || t < 0) return -1;
        int* dist = new int[n];
        int* prev = new int[n];
        dijkstra(s, dist, prev);
        int d = dist[t] == INF ? -1 : dist[t];
        delete[] dist;
        delete[] prev;
        return d;
    }

    // returns route as "L01 -> L02 -> L06"
    string routeText(int s, int t) const
    {
        int* dist = new int[n];
        int* prev = new int[n];
        dijkstra(s, dist, prev);
        string text = "";
        if (dist[t] != INF)
        {
            int* path = new int[n];
            int len = 0;
            for (int x = t; x != -1; x = prev[x]) path[len++] = x;
            for (int i = len - 1; i >= 0; i--)
            {
                text += v[path[i]].id;
                if (i > 0) text += " -> ";
            }
            delete[] path;
        }
        delete[] dist;
        delete[] prev;
        return text;
    }

    // nearest reachable location of a type (PACKING / CHARGING), -1 if none
    int nearestOfType(int s, const string& type, int& bestDist) const
    {
        int* dist = new int[n];
        int* prev = new int[n];
        dijkstra(s, dist, prev);
        int best = -1;
        bestDist = -1;
        for (int i = 0; i < n; i++)
        {
            if (v[i].type != type || dist[i] == INF) continue;
            if (best == -1 || dist[i] < dist[best] || (dist[i] == dist[best] && v[i].id < v[best].id))
                best = i;
        }
        if (best != -1) bestDist = dist[best];
        delete[] dist;
        delete[] prev;
        return best;
    }

    void show() const
    {
        cout << "\n--- Warehouse Layout (" << n << " locations) ---\n";
        for (int i = 0; i < n; i++)
        {
            cout << left << setw(5) << v[i].id << setw(10) << v[i].type << setw(22) << v[i].name << "| ";
            for (Edge* e = v[i].head; e; e = e->next)
                cout << v[e->to].id << "(" << e->dist << (e->blocked ? ",BLOCKED" : "") << ") ";
            cout << "\n";
        }
        cout << right;
    }
};

// racks sit on rack locations
struct Rack
{
    string id, loc;
    Rack* next;
};

// =====================================================================
//  MODULE 2 : INVENTORY  (AVL tree of products + rack stock lists)
// =====================================================================

struct Reservation
{
    string orderId;
    int qty;
    Reservation* next;
};

struct RackStock
{
    string rackId;
    int qty;                 // physical quantity on the rack
    Reservation* res;        // part of qty held for orders
    RackStock* next;

    RackStock(const string& r, int q) : rackId(r), qty(q), res(NULL), next(NULL) {}

    ~RackStock()
    {
        while (res)
        {
            Reservation* t = res;
            res = res->next;
            delete t;
        }
    }

    int reserved() const
    {
        int s = 0;
        for (Reservation* r = res; r; r = r->next) s += r->qty;
        return s;
    }

    int available() const { return qty - reserved(); }

    int reservedFor(const string& orderId) const
    {
        for (Reservation* r = res; r; r = r->next)
            if (r->orderId == orderId) return r->qty;
        return 0;
    }

    void reserve(const string& orderId, int q)
    {
        for (Reservation* r = res; r; r = r->next)
            if (r->orderId == orderId) { r->qty += q; return; }
        Reservation* r = new Reservation;
        r->orderId = orderId; r->qty = q; r->next = res;
        res = r;
    }

    // removes q from this order's reservation (deletes the node if it hits 0)
    void unreserve(const string& orderId, int q)
    {
        Reservation* prev = NULL;
        for (Reservation* r = res; r; prev = r, r = r->next)
        {
            if (r->orderId != orderId) continue;
            r->qty -= q;
            if (r->qty <= 0)
            {
                if (prev) prev->next = r->next; else res = r->next;
                delete r;
            }
            return;
        }
    }
};

struct Product
{
    string id, name;
    double weight;
    int reorderLevel;
    RackStock* stock;

    Product(const string& i, const string& nm, double w, int r)
        : id(i), name(nm), weight(w), reorderLevel(r), stock(NULL) {
    }

    ~Product()
    {
        while (stock)
        {
            RackStock* t = stock;
            stock = stock->next;
            delete t;
        }
    }

    RackStock* findRack(const string& rackId) const
    {
        for (RackStock* s = stock; s; s = s->next)
            if (s->rackId == rackId) return s;
        return NULL;
    }

    RackStock* getOrAddRack(const string& rackId)
    {
        RackStock* s = findRack(rackId);
        if (s) return s;
        s = new RackStock(rackId, 0);
        s->next = stock;
        stock = s;
        return s;
    }

    int total() const { int t = 0; for (RackStock* s = stock; s; s = s->next) t += s->qty; return t; }
    int reserved() const { int t = 0; for (RackStock* s = stock; s; s = s->next) t += s->reserved(); return t; }
    int available() const { return total() - reserved(); }
};

struct AVLNode
{
    Product* p;
    int h;
    AVLNode* left, * right;
    AVLNode(Product* x) : p(x), h(1), left(NULL), right(NULL) {}
};

int height(AVLNode* n) { return n ? n->h : 0; }
int bigger(int a, int b) { return a > b ? a : b; }
void update(AVLNode* n) { n->h = 1 + bigger(height(n->left), height(n->right)); }

AVLNode* rotateRight(AVLNode* y)
{
    AVLNode* x = y->left;
    y->left = x->right;
    x->right = y;
    update(y);
    update(x);
    return x;
}

AVLNode* rotateLeft(AVLNode* x)
{
    AVLNode* y = x->right;
    x->right = y->left;
    y->left = x;
    update(x);
    update(y);
    return y;
}

AVLNode* rebalance(AVLNode* n)
{
    update(n);
    int bf = height(n->left) - height(n->right);
    if (bf > 1)
    {
        if (height(n->left->left) < height(n->left->right))
            n->left = rotateLeft(n->left);          // LR case
        return rotateRight(n);                      // LL case
    }
    if (bf < -1)
    {
        if (height(n->right->right) < height(n->right->left))
            n->right = rotateRight(n->right);       // RL case
        return rotateLeft(n);                       // RR case
    }
    return n;
}

AVLNode* avlInsert(AVLNode* n, Product* p)
{
    if (!n) return new AVLNode(p);
    if (p->id < n->p->id) n->left = avlInsert(n->left, p);
    else                  n->right = avlInsert(n->right, p);
    return rebalance(n);
}

Product* avlFind(AVLNode* n, const string& id)
{
    while (n)
    {
        if (id == n->p->id) return n->p;
        n = id < n->p->id ? n->left : n->right;
    }
    return NULL;
}

AVLNode* avlRemove(AVLNode* n, const string& id)
{
    if (!n) return NULL;
    if (id < n->p->id) n->left = avlRemove(n->left, id);
    else if (id > n->p->id) n->right = avlRemove(n->right, id);
    else
    {
        if (!n->left || !n->right)
        {
            AVLNode* child = n->left ? n->left : n->right;
            delete n->p;
            delete n;
            return child;
        }
        // two children: swap product with inorder successor, then delete that one
        AVLNode* s = n->right;
        while (s->left) s = s->left;
        Product* tmp = n->p;
        n->p = s->p;
        s->p = tmp;
        n->right = avlRemove(n->right, id);
    }
    return rebalance(n);
}

void avlDestroy(AVLNode* n)
{
    if (!n) return;
    avlDestroy(n->left);
    avlDestroy(n->right);
    delete n->p;
    delete n;
}

// =====================================================================
//  MODULE 3 : ORDERS  (linked lists + FIFO queue)
//  MODULE 5 structures: Trip / Stop (picking plan)
// =====================================================================

struct Item
{
    string productId;
    int qty;
    Item* next;
};

struct Stop
{
    string rackId, loc, productId;
    int qty;
    double unitWeight;
    Stop* next;
};

struct Trip
{
    int number;
    string startLoc, packLoc;
    Stop* stops;
    int distance;
    double battery, weight;
    bool done;
    Trip* next;

    Trip(int num) : number(num), stops(NULL), distance(0), battery(0), weight(0), done(false), next(NULL) {}

    ~Trip()
    {
        while (stops)
        {
            Stop* t = stops;
            stops = stops->next;
            delete t;
        }
    }
};

void deleteTrips(Trip*& t)
{
    while (t)
    {
        Trip* x = t;
        t = t->next;
        delete x;
    }
}

struct Order
{
    string id, customer, status, robotId;   // status: PENDING / ASSIGNED / COMPLETED / CANCELLED
    Item* items;
    Trip* trips;
    Order* next;

    Order(const string& i, const string& c)
        : id(i), customer(c), status("PENDING"), robotId(""), items(NULL), trips(NULL), next(NULL) {
    }

    ~Order()
    {
        while (items)
        {
            Item* t = items;
            items = items->next;
            delete t;
        }
        deleteTrips(trips);
    }

    // same product twice gets merged into one line
    void addItem(const string& pid, int q)
    {
        for (Item* it = items; it; it = it->next)
            if (it->productId == pid) { it->qty += q; return; }
        Item* it = new Item;
        it->productId = pid; it->qty = q; it->next = NULL;
        if (!items) { items = it; return; }
        Item* last = items;
        while (last->next) last = last->next;
        last->next = it;
    }
};

// FIFO queue of pending orders (holds pointers, does not own orders)
class OrderQueue
{
    struct Node { Order* o; Node* next; };
    Node* front, * back;
public:
    OrderQueue() : front(NULL), back(NULL) {}
    ~OrderQueue() { while (front) dequeue(); }

    bool empty() const { return front == NULL; }
    Order* peek() const { return front ? front->o : NULL; }

    void enqueue(Order* o)
    {
        Node* n = new Node;
        n->o = o; n->next = NULL;
        if (back) back->next = n; else front = n;
        back = n;
    }

    Order* dequeue()
    {
        if (!front) return NULL;
        Node* n = front;
        Order* o = n->o;
        front = front->next;
        if (!front) back = NULL;
        delete n;
        return o;
    }

    // O(n) removal used when an order is cancelled
    bool remove(Order* o)
    {
        Node* prev = NULL;
        for (Node* n = front; n; prev = n, n = n->next)
        {
            if (n->o != o) continue;
            if (prev) prev->next = n->next; else front = n->next;
            if (back == n) back = prev;
            delete n;
            return true;
        }
        return false;
    }

    void show() const
    {
        if (!front) { cout << "  (no pending orders)\n"; return; }
        int pos = 1;
        for (Node* n = front; n; n = n->next)
            cout << "  " << pos++ << ". " << n->o->id << " (customer " << n->o->customer << ")\n";
    }
};

// =====================================================================
//  MODULE 4 : ROBOTS  (inheritance + polymorphism)
// =====================================================================

class Robot
{
public:
    string id, loc, status;   // AVAILABLE / BUSY / MAINTENANCE / CHARGING / WAITING
    string orderId;           // order it is working on ("" if none)
    string chargerId;         // charger it is at / waiting for
    double battery;
    int ordersDone;
    Robot* next;

    Robot(const string& i, double b, const string& l)
        : id(i), loc(l), status("AVAILABLE"), orderId(""), chargerId(""), battery(b), ordersDone(0), next(NULL) {
    }
    virtual ~Robot() {}

    virtual string type() const = 0;
    virtual double capacity() const = 0;
    virtual double drainRate() const = 0;

    void show() const
    {
        cout << "  " << left << setw(6) << id << setw(11) << type() << right
            << setw(5) << capacity() << " kg  rate " << fixed << setprecision(2) << drainRate()
            << "  battery " << setw(6) << setprecision(1) << battery << "%  at " << loc
            << "  " << status;
        if (orderId != "") cout << " (order " << orderId << ")";
        if (chargerId != "") cout << " [" << chargerId << "]";
        cout << "  done: " << ordersDone << "\n";
    }
};

class Picker : public Robot
{
public:
    Picker(const string& i, double b, const string& l) : Robot(i, b, l) {}
    string type() const { return "Picker"; }
    double capacity() const { return 15.0; }
    double drainRate() const { return 0.20; }
};

class Carrier : public Robot
{
public:
    Carrier(const string& i, double b, const string& l) : Robot(i, b, l) {}
    string type() const { return "Carrier"; }
    double capacity() const { return 30.0; }
    double drainRate() const { return 0.25; }
};

class HeavyDuty : public Robot
{
public:
    HeavyDuty(const string& i, double b, const string& l) : Robot(i, b, l) {}
    string type() const { return "HeavyDuty"; }
    double capacity() const { return 60.0; }
    double drainRate() const { return 0.35; }
};

// =====================================================================
//  MODULE 7 : CHARGING STATIONS  (each has a FIFO waiting queue)
// =====================================================================

struct WaitNode
{
    string robotId;
    WaitNode* next;
};

struct Charger
{
    string id, loc;
    int slots, used;
    WaitNode* qFront, * qBack;
    Charger* next;

    Charger(const string& i, const string& l, int s)
        : id(i), loc(l), slots(s), used(0), qFront(NULL), qBack(NULL), next(NULL) {
    }

    ~Charger() { while (qFront) popWait(); }

    void pushWait(const string& rid)
    {
        WaitNode* w = new WaitNode;
        w->robotId = rid; w->next = NULL;
        if (qBack) qBack->next = w; else qFront = w;
        qBack = w;
    }

    string popWait()
    {
        if (!qFront) return "";
        WaitNode* w = qFront;
        string r = w->robotId;
        qFront = w->next;
        if (!qFront) qBack = NULL;
        delete w;
        return r;
    }

    int waiting() const
    {
        int c = 0;
        for (WaitNode* w = qFront; w; w = w->next) c++;
        return c;
    }
};

// =====================================================================
//  MODULE 8 : UNDO  (stack of reversible admin operations)
// =====================================================================

struct UndoOp
{
    int type;            // 1 = stock update, 2 = pathway status, 3 = robot maintenance
    string a, b;         // product+rack / loc+loc / robot
    int oldQty;
    bool oldBlocked;
    string oldStatus;
    UndoOp* next;
};

class UndoStack
{
    UndoOp* top;
public:
    UndoStack() : top(NULL) {}
    ~UndoStack() { while (top) delete pop(); }

    bool empty() const { return top == NULL; }
    void push(UndoOp* op) { op->next = top; top = op; }

    UndoOp* pop()
    {
        if (!top) return NULL;
        UndoOp* t = top;
        top = top->next;
        t->next = NULL;
        return t;
    }

    void show() const
    {
        if (!top) { cout << "  (history is empty)\n"; return; }
        int i = 1;
        for (UndoOp* op = top; op; op = op->next)
        {
            cout << "  " << i++ << ". ";
            if (op->type == 1)
                cout << "Stock update: " << op->a << " on " << op->b << " (old qty " << op->oldQty << ")\n";
            else if (op->type == 2)
                cout << "Pathway " << op->a << " <-> " << op->b << " was " << (op->oldBlocked ? "BLOCKED" : "OPEN") << "\n";
            else
                cout << "Robot " << op->a << " status was " << op->oldStatus << "\n";
        }
    }
};

// =====================================================================
//  WAREHOUSE  (ties every module together)
// =====================================================================

class Warehouse
{
    Graph g;
    Rack* racks;
    AVLNode* products;
    Order* orders;          // every order ever created
    OrderQueue pending;
    Robot* robots;
    Charger* chargers;
    UndoStack history;

public:
    Warehouse() : racks(NULL), products(NULL), orders(NULL), robots(NULL), chargers(NULL) {}

    ~Warehouse()
    {
        while (racks) { Rack* t = racks; racks = racks->next; delete t; }
        while (orders) { Order* t = orders; orders = orders->next; delete t; }
        while (robots) { Robot* t = robots; robots = robots->next; delete t; }
        while (chargers) { Charger* t = chargers; chargers = chargers->next; delete t; }
        avlDestroy(products);
    }

    // ---------------- lookups ----------------
    Rack* findRack(const string& id) const
    {
        for (Rack* r = racks; r; r = r->next) if (r->id == id) return r;
        return NULL;
    }
    Order* findOrder(const string& id) const
    {
        for (Order* o = orders; o; o = o->next) if (o->id == id) return o;
        return NULL;
    }
    Robot* findRobot(const string& id) const
    {
        for (Robot* r = robots; r; r = r->next) if (r->id == id) return r;
        return NULL;
    }
    Charger* findCharger(const string& id) const
    {
        for (Charger* c = chargers; c; c = c->next) if (c->id == id) return c;
        return NULL;
    }
    string rackLoc(const string& rackId) const
    {
        Rack* r = findRack(rackId);
        return r ? r->loc : "";
    }

    // ---------------- adders (keep lists sorted by id where useful) ----------------
    void addRobot(Robot* r)
    {
        if (!robots || r->id < robots->id) { r->next = robots; robots = r; return; }
        Robot* p = robots;
        while (p->next && p->next->id < r->id) p = p->next;
        r->next = p->next;
        p->next = r;
    }

    void addOrder(Order* o)
    {
        o->next = NULL;
        if (!orders) { orders = o; return; }
        Order* p = orders;
        while (p->next) p = p->next;
        p->next = o;
    }

    void addRack(const string& id, const string& loc)
    {
        Rack* r = new Rack;
        r->id = id; r->loc = loc; r->next = NULL;
        if (!racks) { racks = r; return; }
        Rack* p = racks;
        while (p->next) p = p->next;
        p->next = r;
    }

    // =================================================================
    //  FILE LOADING
    // =================================================================
    // Visual Studio often runs the .exe from a build folder, so look for the
    // data files in a few parent folders too
    string dataDir()
    {
        const char* tries[] = { "", "warehouse/", "../", "../warehouse/", "../../", "../../warehouse/",
                                "../../../", "../../../warehouse/", "../../../../", "../../../../warehouse/" };
        for (int i = 0; i < 10; i++)
        {
            ifstream test((string(tries[i]) + "locations.txt").c_str());
            if (test) return tries[i];
        }
        return "";
    }

    void loadAll()
    {
        string dir = dataDir();
        string a, b, c;
        int x;
        double w;
        int count;

        ifstream f1((dir + "locations.txt").c_str());
        count = 0;
        while (f1 >> a >> b >> c)
            if (g.addLocation(toUpper(a), toUpper(b), c)) count++;
        cout << "Loaded " << count << " locations\n";

        ifstream f2((dir + "pathways.txt").c_str());
        count = 0;
        while (f2 >> a >> b >> x >> c)
            if (g.addPathway(g.find(a), g.find(b), x, toUpper(c) == "BLOCKED")) count++;
        cout << "Loaded " << count << " pathways\n";

        ifstream f3((dir + "racks.txt").c_str());
        count = 0;
        while (f3 >> a >> b)
            if (!findRack(a) && g.find(b) != -1 && g.v[g.find(b)].type == "RACK") { addRack(a, b); count++; }
        cout << "Loaded " << count << " racks\n";

        ifstream f4((dir + "products.txt").c_str());
        count = 0;
        while (f4 >> a >> w >> x >> c)
            if (!avlFind(products, a)) { products = avlInsert(products, new Product(a, c, w, x)); count++; }
        cout << "Loaded " << count << " products\n";

        ifstream f5((dir + "stock.txt").c_str());
        count = 0;
        while (f5 >> a >> b >> x)
        {
            Product* p = avlFind(products, a);
            if (p && findRack(b) && x >= 0) { p->getOrAddRack(b)->qty += x; count++; }
        }
        cout << "Loaded " << count << " stock records\n";

        ifstream f6((dir + "robots.txt").c_str());
        count = 0;
        while (f6 >> a >> b >> w >> c)
        {
            if (findRobot(a) || g.find(c) == -1) continue;
            b = toUpper(b);
            Robot* r = NULL;
            if (b == "PICKER") r = new Picker(a, w, c);
            else if (b == "CARRIER") r = new Carrier(a, w, c);
            else if (b == "HEAVYDUTY" || b == "HEAVY-DUTY") r = new HeavyDuty(a, w, c);
            if (r) { addRobot(r); count++; }
        }
        cout << "Loaded " << count << " robots\n";

        ifstream f7((dir + "chargers.txt").c_str());
        count = 0;
        while (f7 >> a >> b >> x)
        {
            if (findCharger(a) || g.find(b) == -1 || x < 1) continue;
            Charger* ch = new Charger(a, b, x);
            ch->next = chargers;
            chargers = ch;
            count++;
        }
        cout << "Loaded " << count << " chargers\n";

        ifstream f8((dir + "orders.txt").c_str());
        count = 0;
        while (f8 >> a >> b >> x)
        {
            Order* o = new Order(a, b);
            bool ok = !findOrder(a);
            for (int i = 0; i < x; i++)
            {
                int q;
                f8 >> c >> q;
                if (!avlFind(products, c) || q <= 0) ok = false;
                else o->addItem(c, q);
            }
            if (ok && o->items) { addOrder(o); pending.enqueue(o); count++; }
            else delete o;
        }
        cout << "Loaded " << count << " orders\n";

        if (g.n == 0) cout << "WARNING: no layout loaded. Check that the .txt files are next to the program.\n";
    }

    // =================================================================
    //  MODULE 1 MENU
    // =================================================================
    void layoutMenu()
    {
        while (true)
        {
            cout << "\n===== WAREHOUSE LAYOUT =====\n"
                << "1. Show layout\n2. Add location\n3. Add pathway\n4. Block pathway\n"
                << "5. Unblock pathway\n6. Check reachability (BFS)\n7. Shortest route (Dijkstra)\n0. Back\n";
            int c = readInt("Choice: ", 0, 7);
            if (c == 0) return;

            if (c == 1) g.show();
            else if (c == 2)
            {
                string id = readId("Location ID (L##): ", "L", 2);
                if (g.find(id) != -1) { cout << "  Location already exists.\n"; continue; }
                cout << "Type: 1. RACK  2. PACKING  3. CHARGING\n";
                int t = readInt("Choice: ", 1, 3);
                string type = t == 1 ? "RACK" : (t == 2 ? "PACKING" : "CHARGING");
                string name = readLine("Name (no spaces, e.g. Rack_D1): ");
                if (name == "" || name.find(' ') != string::npos) name = id + "_" + type;
                g.addLocation(id, type, name);
                cout << "  Location " << id << " added.\n";
            }
            else if (c == 3)
            {
                int a = g.find(readId("From (L##): ", "L", 2));
                int b = g.find(readId("To   (L##): ", "L", 2));
                if (a == -1 || b == -1) { cout << "  Unknown location.\n"; continue; }
                int d = readInt("Distance (1-100): ", 1, 100);
                if (g.addPathway(a, b, d, false)) cout << "  Pathway added.\n";
                else cout << "  Pathway already exists or both ends are the same.\n";
            }
            else if (c == 4 || c == 5)
            {
                string sa = readId("From (L##): ", "L", 2);
                string sb = readId("To   (L##): ", "L", 2);
                int a = g.find(sa), b = g.find(sb);
                Edge* e = (a == -1 || b == -1) ? NULL : g.getEdge(a, b);
                if (!e) { cout << "  No such pathway.\n"; continue; }
                bool want = (c == 4);
                if (e->blocked == want) { cout << "  Pathway is already " << (want ? "BLOCKED" : "OPEN") << ".\n"; continue; }
                UndoOp* op = new UndoOp;
                op->type = 2; op->a = sa; op->b = sb; op->oldBlocked = e->blocked; op->oldQty = 0; op->next = NULL;
                history.push(op);
                g.setBlocked(a, b, want);
                cout << "  Pathway " << sa << " <-> " << sb << " is now " << (want ? "BLOCKED" : "OPEN") << ".\n";
            }
            else if (c == 6)
            {
                int a = g.find(readId("From (L##): ", "L", 2));
                int b = g.find(readId("To   (L##): ", "L", 2));
                if (a == -1 || b == -1) { cout << "  Unknown location.\n"; continue; }
                cout << (g.reachable(a, b) ? "  Reachable.\n" : "  NOT reachable with current open pathways.\n");
            }
            else if (c == 7)
            {
                int a = g.find(readId("From (L##): ", "L", 2));
                int b = g.find(readId("To   (L##): ", "L", 2));
                if (a == -1 || b == -1) { cout << "  Unknown location.\n"; continue; }
                int d = g.distance(a, b);
                if (d < 0) cout << "  No open route.\n";
                else cout << "  Route: " << g.routeText(a, b) << "  (distance " << d << ")\n";
            }
        }
    }

    // =================================================================
    //  MODULE 2 MENU
    // =================================================================
    void printProducts(AVLNode* n) const
    {
        if (!n) return;
        printProducts(n->left);
        Product* p = n->p;
        cout << "  " << left << setw(5) << p->id << setw(22) << p->name << right
            << fixed << setprecision(1) << setw(5) << p->weight << " kg   total " << setw(3) << p->total()
            << "  reserved " << setw(3) << p->reserved() << "  available " << setw(3) << p->available()
            << "  reorder@" << p->reorderLevel << "\n";
        for (RackStock* s = p->stock; s; s = s->next)
            cout << "        " << s->rackId << " (" << rackLoc(s->rackId) << "): qty " << s->qty
            << ", reserved " << s->reserved() << "\n";
        printProducts(n->right);
    }

    void lowStock(AVLNode* n, int& found) const
    {
        if (!n) return;
        lowStock(n->left, found);
        if (n->p->available() <= n->p->reorderLevel)
        {
            cout << "  LOW: " << n->p->id << " " << n->p->name << " - available " << n->p->available()
                << " (reorder level " << n->p->reorderLevel << ")\n";
            found++;
        }
        lowStock(n->right, found);
    }

    void releaseOrder(AVLNode* n, const string& orderId)
    {
        if (!n) return;
        releaseOrder(n->left, orderId);
        for (RackStock* s = n->p->stock; s; s = s->next)
            s->unreserve(orderId, s->reservedFor(orderId));
        releaseOrder(n->right, orderId);
    }

    void inventoryMenu()
    {
        while (true)
        {
            cout << "\n===== INVENTORY =====\n"
                << "1. Show all products\n2. Search product\n3. Add product\n4. Set stock on a rack\n"
                << "5. Remove product\n6. Low stock alerts\n7. Show racks\n0. Back\n";
            int c = readInt("Choice: ", 0, 7);
            if (c == 0) return;

            if (c == 1)
            {
                if (!products) cout << "  (no products)\n";
                printProducts(products);
            }
            else if (c == 2)
            {
                Product* p = avlFind(products, readId("Product ID (P##): ", "P", 2));
                if (!p) { cout << "  Not found.\n"; continue; }
                cout << "  " << p->id << " " << p->name << ", " << p->weight << " kg, total " << p->total()
                    << ", reserved " << p->reserved() << ", available " << p->available() << "\n";
                for (RackStock* s = p->stock; s; s = s->next)
                {
                    cout << "    " << s->rackId << ": " << s->qty << " (reserved " << s->reserved() << ")";
                    for (Reservation* r = s->res; r; r = r->next) cout << " [" << r->orderId << ":" << r->qty << "]";
                    cout << "\n";
                }
            }
            else if (c == 3)
            {
                string id = readId("New product ID (P##): ", "P", 2);
                if (avlFind(products, id)) { cout << "  Product already exists.\n"; continue; }
                string name = readLine("Name (no spaces): ");
                if (name == "" || name.find(' ') != string::npos) { cout << "  Name must be one word (use _).\n"; continue; }
                double w = readDouble("Unit weight kg (0.1-60): ", 0.1, 60);
                int r = readInt("Reorder level (0-1000): ", 0, 1000);
                products = avlInsert(products, new Product(id, name, w, r));
                cout << "  Product added. Use option 4 to put stock on a rack.\n";
            }
            else if (c == 4)
            {
                Product* p = avlFind(products, readId("Product ID (P##): ", "P", 2));
                if (!p) { cout << "  Product not found.\n"; continue; }
                string rk = readId("Rack ID (RK##): ", "RK", 2);
                if (!findRack(rk)) { cout << "  Rack not found.\n"; continue; }
                RackStock* s = p->getOrAddRack(rk);
                cout << "  Current qty " << s->qty << ", reserved " << s->reserved() << "\n";
                int q = readInt("New quantity (0-10000): ", 0, 10000);
                if (q < s->reserved()) { cout << "  Cannot go below the reserved amount (" << s->reserved() << ").\n"; continue; }
                UndoOp* op = new UndoOp;
                op->type = 1; op->a = p->id; op->b = rk; op->oldQty = s->qty; op->oldBlocked = false; op->next = NULL;
                history.push(op);
                s->qty = q;
                cout << "  Stock updated.\n";
            }
            else if (c == 5)
            {
                string id = readId("Product ID (P##): ", "P", 2);
                Product* p = avlFind(products, id);
                if (!p) { cout << "  Not found.\n"; continue; }
                if (p->reserved() > 0) { cout << "  Product has reservations for orders, cannot remove.\n"; continue; }
                bool inOrder = false;
                for (Order* o = orders; o; o = o->next)
                    if (o->status == "PENDING" || o->status == "ASSIGNED")
                        for (Item* it = o->items; it; it = it->next)
                            if (it->productId == id) inOrder = true;
                if (inOrder) { cout << "  An open order needs this product, cannot remove.\n"; continue; }
                products = avlRemove(products, id);
                cout << "  Product removed.\n";
            }
            else if (c == 6)
            {
                int found = 0;
                lowStock(products, found);
                if (!found) cout << "  All products are above their reorder level.\n";
            }
            else if (c == 7)
            {
                for (Rack* r = racks; r; r = r->next)
                    cout << "  " << r->id << " at " << r->loc << "\n";
                if (readInt("Add a new rack? 1=yes 0=no: ", 0, 1))
                {
                    string id = readId("Rack ID (RK##): ", "RK", 2);
                    string loc = readId("Location (L##): ", "L", 2);
                    int li = g.find(loc);
                    if (findRack(id)) cout << "  Rack already exists.\n";
                    else if (li == -1 || g.v[li].type != "RACK") cout << "  Location must exist and be of type RACK.\n";
                    else { addRack(id, loc); cout << "  Rack added.\n"; }
                }
            }
        }
    }

    // =================================================================
    //  MODULE 3 MENU
    // =================================================================
    void showOrder(Order* o) const
    {
        cout << "  " << o->id << "  customer " << o->customer << "  status " << o->status;
        if (o->robotId != "") cout << "  robot " << o->robotId;
        cout << "\n";
        for (Item* it = o->items; it; it = it->next)
        {
            Product* p = avlFind(products, it->productId);
            cout << "      " << it->productId << " x" << it->qty;
            if (p) cout << "  (" << p->name << ", " << p->weight * it->qty << " kg)";
            cout << "\n";
        }
    }

    // cancelling frees reserved stock and the robot
    void cancelOrder(Order* o)
    {
        releaseOrder(products, o->id);
        if (o->robotId != "")
        {
            Robot* r = findRobot(o->robotId);
            if (r)
            {
                r->orderId = "";
                if (r->status == "BUSY") r->status = "AVAILABLE";
            }
        }
        deleteTrips(o->trips);
        pending.remove(o);
        o->robotId = "";
        o->status = "CANCELLED";
    }

    void orderMenu()
    {
        while (true)
        {
            cout << "\n===== ORDERS =====\n"
                << "1. Create order\n2. Show pending queue\n3. Show all orders\n4. Cancel order\n0. Back\n";
            int c = readInt("Choice: ", 0, 4);
            if (c == 0) return;

            if (c == 1)
            {
                string id = readId("Order ID (O###): ", "O", 3);
                if (findOrder(id)) { cout << "  Order ID already used.\n"; continue; }
                string cust = readId("Customer ID (CU##): ", "CU", 2);
                int k = readInt("How many different products (1-10): ", 1, 10);
                Order* o = new Order(id, cust);
                for (int i = 0; i < k; i++)
                {
                    cout << " Item " << i + 1 << ":\n";
                    Product* p = avlFind(products, readId("  Product ID (P##): ", "P", 2));
                    while (!p) { cout << "  Product not found.\n"; p = avlFind(products, readId("  Product ID (P##): ", "P", 2)); }
                    int q = readInt("  Quantity (1-1000): ", 1, 1000);
                    o->addItem(p->id, q);
                }
                bool enough = true;
                for (Item* it = o->items; it; it = it->next)
                {
                    Product* p = avlFind(products, it->productId);
                    if (p->available() < it->qty)
                    {
                        cout << "  Not enough stock for " << p->id << " (available " << p->available() << ").\n";
                        enough = false;
                    }
                }
                if (!enough) { delete o; cout << "  Order rejected.\n"; continue; }
                addOrder(o);
                pending.enqueue(o);
                cout << "  Order " << id << " added to the pending queue.\n";
            }
            else if (c == 2) pending.show();
            else if (c == 3)
            {
                if (!orders) cout << "  (no orders)\n";
                for (Order* o = orders; o; o = o->next) showOrder(o);
            }
            else if (c == 4)
            {
                Order* o = findOrder(readId("Order ID (O###): ", "O", 3));
                if (!o) { cout << "  Not found.\n"; continue; }
                if (o->status == "COMPLETED" || o->status == "CANCELLED")
                {
                    cout << "  Order is already " << o->status << ".\n";
                    continue;
                }
                cancelOrder(o);
                cout << "  Order cancelled, stock and robot released.\n";
            }
        }
    }

    // =================================================================
    //  MODULE 4 MENU
    // =================================================================
    void robotMenu()
    {
        while (true)
        {
            cout << "\n===== ROBOTS =====\n"
                << "1. Show fleet\n2. Add robot\n3. Toggle maintenance\n0. Back\n";
            int c = readInt("Choice: ", 0, 3);
            if (c == 0) return;

            if (c == 1)
            {
                if (!robots) cout << "  (no robots)\n";
                for (Robot* r = robots; r; r = r->next) r->show();
            }
            else if (c == 2)
            {
                string id = readId("Robot ID (RB##): ", "RB", 2);
                if (findRobot(id)) { cout << "  Robot already exists.\n"; continue; }
                cout << "Type: 1. Picker (15kg)  2. Carrier (30kg)  3. HeavyDuty (60kg)\n";
                int t = readInt("Choice: ", 1, 3);
                double b = readDouble("Battery % (0-100): ", 0, 100);
                string loc = readId("Start location (L##): ", "L", 2);
                if (g.find(loc) == -1) { cout << "  Unknown location.\n"; continue; }
                Robot* r;
                if (t == 1) r = new Picker(id, b, loc);
                else if (t == 2) r = new Carrier(id, b, loc);
                else r = new HeavyDuty(id, b, loc);
                addRobot(r);
                cout << "  Robot added.\n";
            }
            else if (c == 3)
            {
                Robot* r = findRobot(readId("Robot ID (RB##): ", "RB", 2));
                if (!r) { cout << "  Not found.\n"; continue; }
                if (r->status != "AVAILABLE" && r->status != "MAINTENANCE")
                {
                    cout << "  Robot is " << r->status << ", it can only be changed when AVAILABLE or MAINTENANCE.\n";
                    continue;
                }
                UndoOp* op = new UndoOp;
                op->type = 3; op->a = r->id; op->oldStatus = r->status; op->oldQty = 0; op->oldBlocked = false; op->next = NULL;
                history.push(op);
                r->status = (r->status == "AVAILABLE") ? "MAINTENANCE" : "AVAILABLE";
                cout << "  " << r->id << " is now " << r->status << ".\n";
            }
        }
    }

    // =================================================================
    //  MODULE 5 : PICKING PLAN + ROBOT ASSIGNMENT
    // =================================================================

    // Orders the stops of a trip (nearest stop first), sends it to the nearest
    // packing station and calculates distance + battery. Returns false if any
    // part of the route is unreachable.
    bool routeTrip(Trip* t, const string& start, const Robot* r, bool print)
    {
        Stop* left = t->stops;
        Stop* ordered = NULL;
        Stop* tail = NULL;
        string cur = start;
        double carried = 0;
        t->startLoc = start;
        t->distance = 0;
        t->battery = 0;
        t->weight = 0;
        bool ok = true;

        while (left)
        {
            Stop* best = NULL;
            Stop* bestPrev = NULL;
            int bestD = -1;
            Stop* prev = NULL;
            for (Stop* s = left; s; prev = s, s = s->next)
            {
                int d = g.distance(g.find(cur), g.find(s->loc));
                if (d < 0) continue;
                if (!best || d < bestD || (d == bestD && s->rackId < best->rackId))
                {
                    best = s; bestPrev = prev; bestD = d;
                }
            }
            if (!best)
            {
                if (print) cout << "    Rack " << left->rackId << " cannot be reached from " << cur << ".\n";
                ok = false;
                break;
            }
            // move best from 'left' list to 'ordered' list
            if (bestPrev) bestPrev->next = best->next; else left = best->next;
            best->next = NULL;
            if (tail) tail->next = best; else ordered = best;
            tail = best;

            if (print && bestD > 0)
                cout << "    " << g.routeText(g.find(cur), g.find(best->loc)) << "  (" << bestD << ")\n";
            t->distance += bestD;
            t->battery += legBattery(bestD, r->drainRate(), carried, r->capacity());
            carried += best->qty * best->unitWeight;
            if (print)
                cout << fixed << setprecision(1) << "    pick " << best->qty << " x " << best->productId << " from " << best->rackId
                << "  load now " << carried << " kg\n";
            cur = best->loc;
        }
        // put back any stops that could not be placed so nothing is lost
        if (tail) tail->next = left; else ordered = left;
        t->stops = ordered;
        t->weight = carried;
        if (!ok) return false;

        int d;
        int pk = g.nearestOfType(g.find(cur), "PACKING", d);
        if (pk == -1)
        {
            if (print) cout << "    No packing station reachable from " << cur << ".\n";
            return false;
        }
        t->packLoc = g.v[pk].id;
        if (print && d > 0) cout << "    " << g.routeText(g.find(cur), pk) << "  (" << d << ") deliver\n";
        t->distance += d;
        t->battery += legBattery(d, r->drainRate(), carried, r->capacity());
        return true;
    }

    // Builds a full plan of one or more trips for robot r. Returns NULL with a reason on failure.
    Trip* buildPlan(Order* o, Robot* r, string& why)
    {
        int start = g.find(r->loc);
        if (start == -1) { why = "unknown robot location"; return NULL; }

        // ---- step 1: decide which racks to pick from (nearest first) ----
        Stop* picks = NULL;
        Stop* pickTail = NULL;
        for (Item* it = o->items; it; it = it->next)
        {
            Product* p = avlFind(products, it->productId);
            if (!p) { why = "product missing"; break; }
            if (p->weight > r->capacity()) { why = p->id + " is too heavy for a " + r->type(); break; }

            int need = it->qty;
            int racksCount = 0;
            for (RackStock* s = p->stock; s; s = s->next) racksCount++;
            bool* used = new bool[racksCount + 1];
            for (int i = 0; i < racksCount; i++) used[i] = false;

            while (need > 0)
            {
                RackStock* best = NULL;
                int bestIdx = -1, bestD = -1, idx = 0;
                for (RackStock* s = p->stock; s; s = s->next, idx++)
                {
                    if (used[idx] || s->available() <= 0) continue;
                    int d = g.distance(start, g.find(rackLoc(s->rackId)));
                    if (d < 0) continue;
                    if (!best || d < bestD || (d == bestD && s->rackId < best->rackId))
                    {
                        best = s; bestIdx = idx; bestD = d;
                    }
                }
                if (!best) break;
                used[bestIdx] = true;
                int take = best->available() < need ? best->available() : need;
                need -= take;

                Stop* s = new Stop;
                s->rackId = best->rackId; s->loc = rackLoc(best->rackId); s->productId = p->id;
                s->qty = take; s->unitWeight = p->weight; s->next = NULL;
                if (pickTail) pickTail->next = s; else picks = s;
                pickTail = s;
            }
            delete[] used;
            if (need > 0) { why = "not enough reachable stock for " + p->id; break; }
        }
        if (why != "")
        {
            while (picks) { Stop* t = picks; picks = picks->next; delete t; }
            return NULL;
        }

        // ---- step 2: split picks into trips by robot capacity ----
        Trip* plan = NULL;
        Trip* last = NULL;
        Trip* cur = NULL;
        double load = 0;
        int tripNo = 0;
        for (Stop* pk = picks; pk; pk = pk->next)
        {
            int qty = pk->qty;
            while (qty > 0)
            {
                if (!cur)
                {
                    cur = new Trip(++tripNo);
                    if (last) last->next = cur; else plan = cur;
                    last = cur;
                    load = 0;
                }
                int fit = (int)((r->capacity() - load) / pk->unitWeight + 1e-9);
                if (fit <= 0) { cur = NULL; continue; }        // trip full, start a new one
                int take = fit < qty ? fit : qty;

                Stop* s = cur->stops;
                while (s && !(s->rackId == pk->rackId && s->productId == pk->productId)) s = s->next;
                if (s) s->qty += take;
                else
                {
                    s = new Stop(*pk);
                    s->qty = take;
                    s->next = cur->stops;
                    cur->stops = s;
                }
                load += take * pk->unitWeight;
                qty -= take;
            }
        }
        while (picks) { Stop* t = picks; picks = picks->next; delete t; }

        // ---- step 3: route every trip and add up battery ----
        string at = r->loc;
        double totalBattery = 0;
        for (Trip* t = plan; t; t = t->next)
        {
            if (!routeTrip(t, at, r, false)) { why = "route not reachable"; deleteTrips(plan); return NULL; }
            totalBattery += t->battery;
            at = t->packLoc;
        }
        if (r->battery - totalBattery < SAFETY_RESERVE)
        {
            why = "not enough battery (needs " + to_string((int)(totalBattery + 0.999)) + "% + 10% reserve)";
            deleteTrips(plan);
            return NULL;
        }
        return plan;
    }

    void planTotals(Trip* t, int& trips, int& dist, double& batt) const
    {
        trips = 0; dist = 0; batt = 0;
        for (; t; t = t->next) { trips++; dist += t->distance; batt += t->battery; }
    }

    void showPlan(Order* o) const
    {
        cout << "\n  Plan for " << o->id << " (robot " << o->robotId << ")\n";
        for (Trip* t = o->trips; t; t = t->next)
        {
            cout << "  Trip " << t->number << (t->done ? " [DONE]" : "") << ": " << t->startLoc;
            for (Stop* s = t->stops; s; s = s->next)
                cout << " -> " << s->rackId << "(" << s->productId << " x" << s->qty << ")";
            cout << " -> " << t->packLoc << "\n";
            cout << "     distance " << t->distance << ", load " << fixed << setprecision(1) << t->weight
                << " kg, battery " << setprecision(2) << t->battery << "%\n";
        }
    }

    bool assignOrder(Order* o)
    {
        Trip* bestPlan = NULL;
        Robot* bestRobot = NULL;
        int bt = 0, bd = 0;

        cout << "\n  Checking robots for " << o->id << ":\n";
        for (Robot* r = robots; r; r = r->next)
        {
            if (r->status != "AVAILABLE") { cout << "    " << r->id << ": skipped (" << r->status << ")\n"; continue; }
            if (r->battery < CHARGE_LIMIT) { cout << "    " << r->id << ": skipped (battery low, needs charging)\n"; continue; }
            string why = "";
            Trip* plan = buildPlan(o, r, why);
            if (!plan) { cout << "    " << r->id << ": cannot - " << why << "\n"; continue; }
            int t, d;
            double b;
            planTotals(plan, t, d, b);
            cout << "    " << r->id << ": " << t << " trip(s), distance " << d << ", battery " << fixed << setprecision(2) << b << "%\n";
            // choose fewest trips -> shortest distance -> smallest id (list is sorted by id)
            if (!bestPlan || t < bt || (t == bt && d < bd))
            {
                deleteTrips(bestPlan);
                bestPlan = plan; bestRobot = r; bt = t; bd = d;
            }
            else deleteTrips(plan);
        }
        if (!bestPlan) { cout << "  No robot can take this order right now. It stays in the queue.\n"; return false; }

        // reserve stock exactly as planned
        for (Trip* t = bestPlan; t; t = t->next)
            for (Stop* s = t->stops; s; s = s->next)
                avlFind(products, s->productId)->findRack(s->rackId)->reserve(o->id, s->qty);

        o->trips = bestPlan;
        o->robotId = bestRobot->id;
        o->status = "ASSIGNED";
        bestRobot->status = "BUSY";
        bestRobot->orderId = o->id;
        pending.remove(o);
        cout << "  >> " << o->id << " assigned to " << bestRobot->id << " (" << bestRobot->type() << ")\n";
        showPlan(o);
        return true;
    }

    void assignmentMenu()
    {
        while (true)
        {
            cout << "\n===== ASSIGNMENT & PICKING PLAN =====\n"
                << "1. Assign next order in queue\n2. Assign all pending orders\n3. View plan of an order\n0. Back\n";
            int c = readInt("Choice: ", 0, 3);
            if (c == 0) return;

            if (c == 1)
            {
                if (pending.empty()) { cout << "  Queue is empty.\n"; continue; }
                assignOrder(pending.peek());
            }
            else if (c == 2)
            {
                if (pending.empty()) { cout << "  Queue is empty.\n"; continue; }
                // go through the queue once; orders that fail stay in it (in order)
                OrderQueue later;
                while (!pending.empty())
                {
                    Order* o = pending.peek();
                    if (!assignOrder(o)) { pending.dequeue(); later.enqueue(o); }
                }
                while (!later.empty()) pending.enqueue(later.dequeue());
            }
            else if (c == 3)
            {
                Order* o = findOrder(readId("Order ID (O###): ", "O", 3));
                if (!o) cout << "  Not found.\n";
                else if (!o->trips) cout << "  This order has no plan (status " << o->status << ").\n";
                else showPlan(o);
            }
        }
    }

    // =================================================================
    //  MODULE 6 : EXECUTION
    // =================================================================

    // runs the next trip of an order; everything is checked before anything changes
    void executeNextTrip(Order* o)
    {
        if (o->status != "ASSIGNED") { cout << "  Order is " << o->status << ", nothing to execute.\n"; return; }
        Robot* r = findRobot(o->robotId);
        if (!r) { cout << "  Robot missing.\n"; return; }
        if (r->status != "BUSY") { cout << "  Robot " << r->id << " is " << r->status << ". Finish charging first.\n"; return; }

        Trip* t = o->trips;
        while (t && t->done) t = t->next;
        if (!t) return;

        cout << "\n  Executing trip " << t->number << " of " << o->id << " with " << r->id << "\n";
        int plannedDist = t->distance;

        // 1. route check (recalculated with current open pathways)
        if (!routeTrip(t, r->loc, r, false))
        {
            cout << "  FAILED: route is blocked and no other path exists. Unblock a pathway and try again.\n";
            return;
        }
        // 2. capacity check
        if (t->weight > r->capacity() + 1e-9)
        {
            cout << "  FAILED: load " << t->weight << " kg is over capacity.\n";
            return;
        }
        // 3. battery check
        if (r->battery - t->battery < SAFETY_RESERVE)
        {
            cout << "  FAILED: battery " << r->battery << "% is not enough (needs " << t->battery
                << "% + reserve). Send robot to charge.\n";
            return;
        }
        // 4. reservation check
        for (Stop* s = t->stops; s; s = s->next)
        {
            Product* p = avlFind(products, s->productId);
            RackStock* rs = p ? p->findRack(s->rackId) : NULL;
            if (!rs || rs->reservedFor(o->id) < s->qty || rs->qty < s->qty)
            {
                cout << "  FAILED: reserved stock for " << s->productId << " on " << s->rackId << " is missing.\n";
                return;
            }
        }

        // all good -> now actually do it
        if (t->distance != plannedDist)
            cout << "  Note: route was recalculated (planned " << plannedDist << ", now " << t->distance << ")\n";
        routeTrip(t, r->loc, r, true);
        for (Stop* s = t->stops; s; s = s->next)
        {
            RackStock* rs = avlFind(products, s->productId)->findRack(s->rackId);
            rs->qty -= s->qty;
            rs->unreserve(o->id, s->qty);
        }
        r->battery -= t->battery;
        r->loc = t->packLoc;
        t->done = true;
        cout << "  Trip done. Distance " << t->distance << ", battery used " << fixed << setprecision(2) << t->battery
            << "%, robot now at " << r->loc << " with " << setprecision(1) << r->battery << "%\n";

        bool allDone = true;
        for (Trip* x = o->trips; x; x = x->next) if (!x->done) allDone = false;
        if (allDone)
        {
            o->status = "COMPLETED";
            r->orderId = "";
            r->status = "AVAILABLE";
            r->ordersDone++;
            cout << "  Order " << o->id << " COMPLETED.\n";
        }
        if (r->battery < CHARGE_LIMIT)
        {
            cout << "  Battery below " << CHARGE_LIMIT << "%, sending " << r->id << " to charge.\n";
            sendToCharge(r);
        }
    }

    // =================================================================
    //  MODULE 7 : CHARGING
    // =================================================================
    void sendToCharge(Robot* r)
    {
        if (r->status == "CHARGING" || r->status == "WAITING") { cout << "  Already " << r->status << ".\n"; return; }
        if (r->status == "MAINTENANCE") { cout << "  Robot is in maintenance.\n"; return; }

        int from = g.find(r->loc);
        Charger* freeBest = NULL;
        Charger* anyBest = NULL;
        int freeD = -1, anyD = -1;
        for (Charger* c = chargers; c; c = c->next)
        {
            int d = g.distance(from, g.find(c->loc));
            if (d < 0 || d * r->drainRate() > r->battery) continue;   // unreachable or not enough battery to get there
            if (!anyBest || d < anyD || (d == anyD && c->id < anyBest->id)) { anyBest = c; anyD = d; }
            if (c->used < c->slots && (!freeBest || d < freeD || (d == freeD && c->id < freeBest->id)))
            {
                freeBest = c; freeD = d;
            }
        }
        Charger* c = freeBest ? freeBest : anyBest;
        int d = freeBest ? freeD : anyD;
        if (!c) { cout << "  No charging station can be reached by " << r->id << ".\n"; return; }

        if (d > 0) cout << "  Route: " << g.routeText(from, g.find(c->loc)) << " (" << d << ")\n";
        r->battery -= d * r->drainRate();
        if (r->battery < 0) r->battery = 0;
        r->loc = c->loc;
        r->chargerId = c->id;
        if (c->used < c->slots)
        {
            c->used++;
            r->status = "CHARGING";
            cout << "  " << r->id << " is charging at " << c->id << " (" << c->loc << ").\n";
        }
        else
        {
            c->pushWait(r->id);
            r->status = "WAITING";
            cout << "  All slots busy. " << r->id << " joined the waiting queue at " << c->id << ".\n";
        }
    }

    void finishCharging(Robot* r)
    {
        if (r->status != "CHARGING") { cout << "  " << r->id << " is not charging.\n"; return; }
        Charger* c = findCharger(r->chargerId);
        r->battery = 100.0;
        r->status = r->orderId != "" ? "BUSY" : "AVAILABLE";
        r->chargerId = "";
        cout << "  " << r->id << " fully charged (100%), now " << r->status << ".\n";
        if (!c) return;
        c->used--;
        // first robot in the waiting queue takes the free slot
        while (c->qFront)
        {
            Robot* w = findRobot(c->popWait());
            if (w && w->status == "WAITING")
            {
                w->status = "CHARGING";
                c->used++;
                cout << "  " << w->id << " moved from the waiting queue to a charging slot.\n";
                break;
            }
        }
    }

    void executionMenu()
    {
        while (true)
        {
            cout << "\n===== EXECUTION & CHARGING =====\n"
                << "1. Execute next trip of an order\n2. Execute whole order\n3. Send robot to charge\n"
                << "4. Finish charging a robot\n5. Auto-send all low battery robots\n6. Show charging stations\n0. Back\n";
            int c = readInt("Choice: ", 0, 6);
            if (c == 0) return;

            if (c == 1 || c == 2)
            {
                Order* o = findOrder(readId("Order ID (O###): ", "O", 3));
                if (!o) { cout << "  Not found.\n"; continue; }
                if (c == 1) executeNextTrip(o);
                else
                {
                    if (o->status != "ASSIGNED") cout << "  Order is " << o->status << ", nothing to execute.\n";
                    int guard = 0;
                    while (o->status == "ASSIGNED" && guard++ < 100)
                    {
                        Trip* before = o->trips;
                        while (before && before->done) before = before->next;
                        executeNextTrip(o);
                        if (before && !before->done) break;   // a trip failed, stop
                    }
                }
            }
            else if (c == 3)
            {
                Robot* r = findRobot(readId("Robot ID (RB##): ", "RB", 2));
                if (!r) cout << "  Not found.\n"; else sendToCharge(r);
            }
            else if (c == 4)
            {
                Robot* r = findRobot(readId("Robot ID (RB##): ", "RB", 2));
                if (!r) cout << "  Not found.\n"; else finishCharging(r);
            }
            else if (c == 5)
            {
                int n = 0;
                for (Robot* r = robots; r; r = r->next)
                    if (r->battery < CHARGE_LIMIT && (r->status == "AVAILABLE" || r->status == "BUSY"))
                    {
                        cout << " " << r->id << " (" << fixed << setprecision(1) << r->battery << "%):\n";
                        sendToCharge(r);
                        n++;
                    }
                if (!n) cout << "  No robot is below " << CHARGE_LIMIT << "%.\n";
            }
            else if (c == 6)
            {
                for (Charger* ch = chargers; ch; ch = ch->next)
                {
                    cout << "  " << ch->id << " at " << ch->loc << "  slots " << ch->used << "/" << ch->slots << "  waiting:";
                    if (!ch->qFront) cout << " none";
                    for (WaitNode* w = ch->qFront; w; w = w->next) cout << " " << w->robotId;
                    cout << "\n";
                }
            }
        }
    }

    // =================================================================
    //  MODULE 8 : UNDO
    // =================================================================
    void undoLast()
    {
        UndoOp* op = history.pop();
        if (!op) { cout << "  Nothing to undo.\n"; return; }

        if (op->type == 1)
        {
            Product* p = avlFind(products, op->a);
            RackStock* s = p ? p->findRack(op->b) : NULL;
            if (!s) cout << "  Cannot undo: product or rack no longer exists.\n";
            else if (op->oldQty < s->reserved()) cout << "  Cannot undo: stock is now reserved by orders.\n";
            else { s->qty = op->oldQty; cout << "  Undone: " << op->a << " on " << op->b << " back to " << op->oldQty << ".\n"; }
        }
        else if (op->type == 2)
        {
            g.setBlocked(g.find(op->a), g.find(op->b), op->oldBlocked);
            cout << "  Undone: pathway " << op->a << " <-> " << op->b << " is " << (op->oldBlocked ? "BLOCKED" : "OPEN") << " again.\n";
        }
        else
        {
            Robot* r = findRobot(op->a);
            if (!r) cout << "  Cannot undo: robot missing.\n";
            else if (r->status != "AVAILABLE" && r->status != "MAINTENANCE") cout << "  Cannot undo: robot is " << r->status << " now.\n";
            else { r->status = op->oldStatus; cout << "  Undone: " << r->id << " is " << r->status << " again.\n"; }
        }
        delete op;
    }

    void undoMenu()
    {
        while (true)
        {
            cout << "\n===== HISTORY & UNDO =====\n1. Show history\n2. Undo last operation\n0. Back\n";
            int c = readInt("Choice: ", 0, 2);
            if (c == 0) return;
            if (c == 1) history.show();
            else undoLast();
        }
    }

    // quick overview on the main screen
    void summary() const
    {
        int pend = 0, asg = 0, done = 0, avail = 0;
        for (Order* o = orders; o; o = o->next)
        {
            if (o->status == "PENDING") pend++;
            else if (o->status == "ASSIGNED") asg++;
            else if (o->status == "COMPLETED") done++;
        }
        for (Robot* r = robots; r; r = r->next) if (r->status == "AVAILABLE") avail++;
        cout << "Orders: " << pend << " pending, " << asg << " in progress, " << done << " completed | "
            << avail << " robot(s) available\n";
    }
};

// =====================================================================
//  MAIN
// =====================================================================
int main()
{
    cout << "=================================================\n"
        << "  INTELLIGENT WAREHOUSE ROBOT SYSTEM\n"
        << "=================================================\n";
    Warehouse w;
    w.loadAll();

    while (true)
    {
        cout << "\n================ MAIN MENU ================\n";
        w.summary();
        cout << "1. Warehouse layout\n2. Inventory\n3. Orders\n4. Robots\n"
            << "5. Assignment & picking plan\n6. Execution & charging\n7. History & undo\n0. Exit\n";
        int c = readInt("Choice: ", 0, 7);
        if (c == 0) break;
        if (c == 1) w.layoutMenu();
        else if (c == 2) w.inventoryMenu();
        else if (c == 3) w.orderMenu();
        else if (c == 4) w.robotMenu();
        else if (c == 5) w.assignmentMenu();
        else if (c == 6) w.executionMenu();
        else if (c == 7) w.undoMenu();
    }
    cout << "Goodbye!\n";
    return 0;
}
