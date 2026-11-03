#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

#include <iostream>
#include <functional>
#include <vector>
#include <random>
#include <chrono>
#include <cstring>
#include <cmath>
#include <cstdint>

#if defined(__GNUC__) || defined(__clang__)
    #define RESTRICT __restrict__
#elif defined(_MSC_VER)
    #define RESTRICT __restrict
#else
    #define RESTRICT
#endif


using namespace LGDL;

static inline bool IsFiniteF(float v) { return std::isfinite(v); }
static inline bool IsFiniteD(double v) { return std::isfinite(v); }
static inline float SafeF(float v, float fallback = 0.0f) { return std::isfinite(v) ? v : fallback; }
static inline double SafeD(double v, double fallback = 0.0) { return std::isfinite(v) ? v : fallback; }

#ifdef NDEBUG
static inline float SafeHotF(float v, float fallback = 0.0f) { return v; }
static inline double SafeHotD(double v, double fallback = 0.0) { return v; }
#else
static inline float SafeHotF(float v, float fallback = 0.0f) { return SafeF(v, fallback); }
static inline double SafeHotD(double v, double fallback = 0.0) { return SafeD(v, fallback); }
#endif

static inline double NormalizeAngle(double a)
{
    while (a <= -PI) a += 2.0 * PI;
    while (a > PI) a -= 2.0 * PI;
    return a;
}

static inline bool IsFiniteCamera(const Camera& cam)
{
    return std::isfinite(cam.position.x)
        && std::isfinite(cam.position.y)
        && std::isfinite(cam.zoom)
        && cam.zoom > 0.0f
        && std::isfinite(cam.aspectRatio)
        && cam.aspectRatio > 0.0f;
}

static inline void ResetCamera(Camera& cam)
{
    cam.position = {500.0f, -3.0f};
    cam.zoom = 0.1f;
    //cam.aspectRatio = 1.0f;
}

static inline void ValidateCamera(Camera& cam)
{
    if (!IsFiniteCamera(cam))
    {
        std::cerr << "[CAMERA] invalid camera values detected, resetting camera\n";
        ResetCamera(cam);
    }
}

struct InputState
{
    static constexpr int MaxKeys = GLFW_KEY_LAST + 1;

    bool current[MaxKeys]  = {};
    bool pressed[MaxKeys]  = {};
    bool released[MaxKeys] = {};

    void ResetEdges()
    {
        memset(pressed,  0, sizeof(pressed));
        memset(released, 0, sizeof(released));
    }

    bool IsDown(int key) const
    {
        return key >= 0 && key < MaxKeys && current[key];
    }

    bool WasPressed(int key) const
    {
        return key >= 0 && key < MaxKeys && pressed[key];
    }

    bool WasReleased(int key) const
    {
        return key >= 0 && key < MaxKeys && released[key];
    }
};

static void KeyCallback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    if (!window || key < 0 || key >= InputState::MaxKeys)
        return;

    auto* state = static_cast<InputState*>(glfwGetWindowUserPointer(window));
    if (!state)
        return;

    if (action == GLFW_PRESS)
    {
        if (!state->current[key])
            state->pressed[key] = true;

        state->current[key] = true;
    }
    else if (action == GLFW_RELEASE)
    {
        state->released[key] = true;
        state->current[key] = false;
    }
}

float dist(float x1, float y1, float x2, float y2)
{
    float x = x1 - x2;
    float y = y1 - y2;

    return hypot(x, y);
}

enum class NodeType
{
    Normal,
    Input,
    Output,
    Port
};

struct Node
{
    //int ID // in case this is necessary later, but for now I'll just use vector indices

    NodeType type;

    float x;
    float y;

    float bias;

    Node(float X, float Y, float B, NodeType t = NodeType::Normal) : x(SafeF(X)), y(SafeF(Y)), bias(SafeF(B)), type(t) {};
};

struct Nodes
{
    std::vector<NodeType> type;

    std::vector<float> x;
    std::vector<float> y;

    std::vector<float> current;
    std::vector<float> next;

    std::vector<float> bias;

    void AddNode(const Node& n)
    {
        type.push_back(n.type);

        x.push_back(SafeF(n.x));
        y.push_back(SafeF(n.y));

        current.push_back(0);
        next.push_back(0);

        bias.push_back(SafeF(n.bias));
    }

    Nodes(void) {};

    Nodes(const std::vector<Node>& nodes)
    {
        for(const Node& n : nodes)
        {
            AddNode(n);
        }
    }
};

struct Connection
{
    int from;
    int to;

    float weight;

    int ringLength;

    int delay; // in substeps
    int pos;

    float plasticity;

    float rigidity;

    void CaulculateDelay(std::vector<Node>& n)
    {
        Node f = n[from];
        Node t = n[to];
        float fx = SafeF(f.x);
        float fy = SafeF(f.y);
        float tx = SafeF(t.x);
        float ty = SafeF(t.y);
        float distance = dist(fx, fy, tx, ty);
        if (!IsFiniteF(distance))
            distance = 0.0f;
        delay = (int)ceil(distance * 5.0f);
        delay = max(delay, 1);
    }

    Connection(int f, int t, float w, float p, int d, int P = 0, float r = 0) : from(f), to(t), weight(w), plasticity(p), delay(d), pos(P), rigidity(r) // input with given delay
    {
        ringLength = delay + 1;
    };

    Connection(int f, int t, float w, float p, std::vector<Node>& n, int P = 0, float r = 0) : from(f), to(t), weight(w), plasticity(p), pos(P), rigidity(r) // input without given delay
    {
        CaulculateDelay(n);

        ringLength = delay + 1;
    };
};

struct Connections
{
    std::vector<int> from;
    std::vector<int> to;

    std::vector<float> weight;

    std::vector<int> delay;
    std::vector<int> writeIndex; //relative

    std::vector<int> ringStart;
    std::vector<int> ringLength;

    std::vector<float> outputs;

    std::vector<int> pos;

    std::vector<float> plasticity;

    std::vector<float> rigidity;

    void AddConnection(const Connection& c)
    {
        from.push_back(c.from);
        to.push_back(c.to);

        weight.push_back(c.weight);

        delay.push_back(c.delay);
        writeIndex.push_back(0);

        ringStart.push_back(outputs.size()); // starts ring at end of outputs
        ringLength.push_back(c.ringLength);

        std::vector<float> o = std::vector<float>(c.ringLength, 0.0);

        outputs.insert(outputs.end(), o.begin(), o.end());

        pos.push_back(c.pos);

        plasticity.push_back(c.plasticity);

        rigidity.push_back(c.rigidity);
    }

    Connections(void) {};

    Connections(std::vector<Connection>& cons)
    {
        for(const Connection& c : cons)
        {
            AddConnection(c);
        }
    }
};

struct Port
{
    int groupID;

    std::vector<int> nodeIDs; // local
};

struct NodeGroup
{
    std::vector<Node> nodes;
    std::vector<Connection> connections;
};

std::mt19937 rng(std::random_device{}());

static inline uint32_t FastRandomBits()
{
    static thread_local uint32_t state = 0x853c49e6u ^ static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&state));
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

static inline float FastRandomFloat()
{
    return static_cast<float>(static_cast<int32_t>(FastRandomBits())) * (1.0f / 2147483648.0f);
}

double Random()
{
    static std::uniform_real_distribution<float> dist(-1.0, 1.0);
    return dist(rng);
}

double LocalRandom()
{
    static thread_local std::mt19937 localRng(std::random_device{}());
    static thread_local std::uniform_real_distribution<float> dist(-1.0, 1.0);
    return dist(localRng);
}

/*void MergeGroups(
    NodeGroup& from, // connect this one (owner)
    NodeGroup& to // to this one
)
{
    int fromLength = from.nodes.size();
    from.nodes.insert(from.nodes.end(),to.nodes.begin(),to.nodes.end()); // addes the node groups together

    for(Connection& c : to.connections)
    {
        Connection nc = c;

        nc.from += fromLength;
        nc.to += fromLength;

        from.connections.push_back(nc);
    }

    for(int fromID : from.outputIDs)
    {
        for(int toLocalID : to.inputIDs)
        {   
            int toID = toLocalID + fromLength;

            from.connections.push_back(
                Connection(
                    fromID,
                    toID,
                    Random(),
                    from.nodes
                )
            );
        }
    }
}*/

std::vector<int> GetInputList(NodeGroup& nodeGroup)
{
    std::vector<int> list;

    for(int i = 0; i < nodeGroup.nodes.size(); i++)
    {
        if(nodeGroup.nodes[i].type == NodeType::Input)
        {
            list.push_back(i);
        }
    }

    return list;
}

std::vector<int> GetOutputList(NodeGroup& nodeGroup)
{
    std::vector<int> list;

    for(int i = 0; i < nodeGroup.nodes.size(); i++)
    {
        if(nodeGroup.nodes[i].type == NodeType::Output)
        {
            list.push_back(i);
        }
    }

    return list;
}

struct Hormones
{
    // 0 = baseline
    // 1 = exciter
    // -1 = supressor

    float reinforcement = 0; // how much hebbian learning is applied
    float connectionGain = 0; // how much outgoing signals are multiplied by
    float excitment = 0; // how much the summed input signals are multiplied by
    float exploration = 0; // how much weights and signals are randomly changed

    void Normalize()
    {
        reinforcement = reinforcement / (1 + std::fabs(reinforcement));
        connectionGain = connectionGain / (1 + std::fabs(connectionGain));
        excitment = excitment / (1 + std::fabs(excitment));
        exploration = exploration / (1 + std::fabs(exploration));
    }

    void Decay(double dt)
    {
        reinforcement *= exp(-dt * 5);
        connectionGain *= exp(-dt * 5);
        excitment *= exp(-dt * 5);
        exploration *= exp(-dt * 5);
    }
};

struct Network
{
    Nodes nodes;
    Connections connections;

    std::vector<int> activeNodes;
    
    std::vector<int> inputList;
    std::vector<int> outputList;

    Hormones hormones;
    Hormones hormonesEffect; // static, how much hormones are applied

    Network(NodeGroup& g)
    {
        nodes = Nodes(g.nodes);
        connections = Connections(g.connections);

        for(int i = 0; i < nodes.type.size(); i++)
        {
            if(nodes.type[i] != NodeType::Input)
            {
                activeNodes.push_back(i);
            }
        }
        
        inputList = GetInputList(g);
        outputList = GetOutputList(g);

        // sort connections

        std::vector<int> order(connections.from.size());

        for(int i = 0; i < order.size(); i++)
        {
            order[i] = i;
        }

        //std::cout << connections.from.size() << ", " << order.size() << "\n";

        std::sort(
            order.begin(),
            order.end(),
            [&](int a, int b)
            {
                if(connections.to[a] != connections.to[b])
                {
                    return connections.to[a] < connections.to[b];
                }

                return connections.from[a] < connections.from[b];
            }
        );

        //std::cout << "sorted!" << "\n";

        Connections sorted;

        sorted.from.resize(order.size());
        sorted.to.resize(order.size());

        sorted.weight.resize(order.size());

        sorted.delay.resize(order.size());
        sorted.writeIndex.resize(order.size());

        sorted.ringStart.resize(order.size());
        sorted.ringLength.resize(order.size());

        sorted.pos.resize(order.size());

        sorted.plasticity.resize(order.size());

        sorted.rigidity.resize(order.size());

        //std::cout << "resized!" << "\n";

        for(int i = 0; i < order.size(); i++)
        {
            int old = order[i];

            sorted.from[i] = connections.from[old];
            sorted.to[i] = connections.to[old];

            sorted.weight[i] = connections.weight[old];

            sorted.delay[i] = connections.delay[old];
            sorted.writeIndex[i] = connections.writeIndex[old];

            sorted.ringStart[i] = connections.ringStart[old];
            sorted.ringLength[i] = connections.ringLength[old];

            sorted.pos[i] = connections.pos[old];

            sorted.plasticity[i] = connections.plasticity[old];

            sorted.rigidity[i] = connections.rigidity[old];
        }

        //std::cout << "moving!" << "\n";

        sorted.outputs = std::move(connections.outputs);
        connections = std::move(sorted);

        //std::cout << "moved!" << "\n";
    };
};

void RunNN(Network& network, bool profile = false)
{
    Nodes& nodes = network.nodes;
    Connections& connections = network.connections;
    auto& active = network.activeNodes;

    // Hoist all pointers once — avoids repeated reference indirection
    const int*   RESTRICT from       = connections.from.data();
    const int*   RESTRICT to         = connections.to.data();
    float* RESTRICT weight           = connections.weight.data();
    const int*   RESTRICT delay      = connections.delay.data();
    const int*   RESTRICT ringStart  = connections.ringStart.data();
    const int*   RESTRICT ringLength = connections.ringLength.data();
    int*         RESTRICT writeIndex = connections.writeIndex.data();
    float*       RESTRICT outputs    = connections.outputs.data();
    const float* RESTRICT plasticity = connections.plasticity.data();
    const float*  RESTRICT rigidity      = connections.rigidity.data();

    const float* RESTRICT current    = nodes.current.data();
    float*       RESTRICT next       = nodes.next.data();
    const float* RESTRICT bias       = nodes.bias.data();
    const int*   RESTRICT activeArr  = active.data();

    const float reinforcement = network.hormones.reinforcement * network.hormonesEffect.reinforcement;
    const float connectionGain = network.hormones.connectionGain * network.hormonesEffect.connectionGain;
    const float excitement = network.hormones.excitment * network.hormonesEffect.excitment;
    const float exploration = network.hormones.exploration * network.hormonesEffect.exploration;

    const float gainScale = 1.0f + connectionGain;
    const float explorationFactor = exploration * 0.5f + 0.5f;
    const float explorationWeight = explorationFactor * 0.1f;
    const float explorationActivation = explorationFactor * 0.25f;

    const int numConnections = (int)connections.from.size();
    const int numActive      = (int)active.size();

    auto t0 = profile ? std::chrono::high_resolution_clock::now()
                      : std::chrono::high_resolution_clock::time_point{};

    // --- Connection loop ---
    for (int c = 0; c < numConnections; c++)
    {
        const int rs  = ringStart[c];
        const int len = ringLength[c];
        int       w   = writeIndex[c];

        // Write current value into ring buffer (increased by connectionGain)
        float outVal = current[from[c]] * gainScale;
        outputs[rs + w] = SafeHotF(outVal);

        // Compute read index branchlessly
        int r = w - delay[c];
        r += (r >> 31) & len;   // branchless: if r<0, add len
        r += rs;

        const float delayedVal = outputs[r];

        // Advance write pointer branchlessly
        w++;
        w -= len & -(w == len); // branchless wrap: if w==len, subtract len
        writeIndex[c] = w;

        // hebbian learning
        float wc = weight[c];
        const int toIndex = to[c];
        wc += plasticity[c] * current[toIndex] * delayedVal * reinforcement;
        wc += FastRandomFloat() * explorationWeight * (1.0f - rigidity[c]); // exploration
        wc = min(max(wc, -1.0f), 1.0f); // hard clamps wc between -1 and 1
        weight[c] = wc;

        next[toIndex] += delayedVal * wc;
#ifndef NDEBUG
        next[to[c]] = SafeF(next[to[c]]);
#endif
    }

    if (profile) {
        auto t1 = std::chrono::high_resolution_clock::now();
        //std::cout << "Connection: " << (t1 - t0) << "\n";
        t0 = t1;
    }

    // --- Node activation loop ---
    // Softsign: v / (1 + |v|)
    // Written to help auto-vectorization: no early-out, pure math
    for (int n = 0; n < numActive; n++)
    {
        const int   an = activeArr[n];
        const float v  = next[an] * (1.0f + excitement) + bias[an] + FastRandomFloat() * explorationActivation; // excitement and exploration
        const float av = std::abs(v);           // float abs, never integer abs

        float cur = v / (1.0f + av);
        nodes.current[an] = SafeHotF(cur);
        nodes.next[an]    = 0.0f;
    }

    if (profile) {
        auto t1 = std::chrono::high_resolution_clock::now();
        //std::cout << "Node: " << (t1 - t0) << "\n";
    }
}

struct GroupConnection
{
    int fromPort;

    int toPort;

    bool bidirectional;
};

struct Genome
{
    std::vector<NodeGroup> groups;
    std::unordered_map<int, Port> ports;

    std::vector<GroupConnection> connections;

    float idealDistance = 1.0f;
    float maxDensity = 0.25f;

    Hormones hormonesEffect; // static, how much hormones are applied
};

static void RecalculateAllConnectionDelays(NodeGroup& group)
{
    for (Connection& c : group.connections)
    {
        Node& f = group.nodes[c.from];
        Node& t = group.nodes[c.to];
        float fx = SafeF(f.x);
        float fy = SafeF(f.y);
        float tx = SafeF(t.x);
        float ty = SafeF(t.y);
        float distance = dist(fx, fy, tx, ty);
        if (!IsFiniteF(distance))
            distance = 0.0f;
        c.delay = (int)ceil(distance * 5.0f);
        c.delay = max(c.delay, 1);
        c.ringLength = c.delay + 1;
    }
}

static void EaseNetworkToIdealDistance(NodeGroup& group, float idealDistance, int iterations = 4, float stiffness = 0.2f)
{
    if (idealDistance <= 0.0f)
        idealDistance = 1.0f;

    int nodeCount = (int)group.nodes.size();
    if (nodeCount == 0)
        return;

    std::vector<float> moveX(nodeCount, 0.0f);
    std::vector<float> moveY(nodeCount, 0.0f);
    std::vector<int> moveCount(nodeCount, 0);

    for (int iter = 0; iter < iterations; iter++)
    {
        std::fill(moveX.begin(), moveX.end(), 0.0f);
        std::fill(moveY.begin(), moveY.end(), 0.0f);
        std::fill(moveCount.begin(), moveCount.end(), 0);

        for (const Connection& c : group.connections)
        {
            const Node& from = group.nodes[c.from];
            const Node& to = group.nodes[c.to];

            float dx = SafeF(to.x) - SafeF(from.x);
            float dy = SafeF(to.y) - SafeF(from.y);
            float length = hypot(dx, dy);

            if (!IsFiniteF(length) || length <= 1e-6f)
                continue;

            float difference = length - idealDistance;
            float correction = (difference * 0.5f) / length;

            float deltaX = dx * correction;
            float deltaY = dy * correction;

            moveX[c.from] += deltaX;
            moveY[c.from] += deltaY;
            moveCount[c.from] += 1;

            moveX[c.to] -= deltaX;
            moveY[c.to] -= deltaY;
            moveCount[c.to] += 1;
        }

        for (int i = 0; i < nodeCount; i++)
        {
            if (moveCount[i] == 0)
                continue;

            group.nodes[i].x += (moveX[i] / moveCount[i]) * stiffness;
            group.nodes[i].y += (moveY[i] / moveCount[i]) * stiffness;

            group.nodes[i].x = SafeF(group.nodes[i].x);
            group.nodes[i].y = SafeF(group.nodes[i].y);
        }
    }
}

static void ApplyDensityRepulsion(NodeGroup& group, float maxDensity, int iterations = 3, float strength = 0.15f)
{
    if (maxDensity <= 0.0f)
        return;

    int nodeCount = (int)group.nodes.size();
    if (nodeCount < 2)
        return;

    std::vector<float> moveX(nodeCount, 0.0f);
    std::vector<float> moveY(nodeCount, 0.0f);

    for (int iter = 0; iter < iterations; iter++)
    {
        std::fill(moveX.begin(), moveX.end(), 0.0f);
        std::fill(moveY.begin(), moveY.end(), 0.0f);

        for (int a = 0; a < nodeCount; a++)
        {
            for (int b = a + 1; b < nodeCount; b++)
            {
                float dx = SafeF(group.nodes[b].x) - SafeF(group.nodes[a].x);
                float dy = SafeF(group.nodes[b].y) - SafeF(group.nodes[a].y);
                float length = hypot(dx, dy);

                if (!IsFiniteF(length) || length <= 1e-6f)
                {
                    float angle = static_cast<float>(Random() * 6.28318530717958647692);
                    dx = cos(angle);
                    dy = sin(angle);
                    length = 1.0f;
                }

                if (length < maxDensity)
                {
                    float overlap = maxDensity - length;
                    float force = overlap * strength * 0.5f;
                    float ux = dx / length;
                    float uy = dy / length;

                    moveX[a] -= ux * force;
                    moveY[a] -= uy * force;
                    moveX[b] += ux * force;
                    moveY[b] += uy * force;
                }
            }
        }

        for (int i = 0; i < nodeCount; i++)
        {
            group.nodes[i].x += moveX[i];
            group.nodes[i].y += moveY[i];

            group.nodes[i].x = SafeF(group.nodes[i].x);
            group.nodes[i].y = SafeF(group.nodes[i].y);
        }
    }
}

NodeGroup ConstructNodeGroup(const std::vector<Node>& nodes)
{
    NodeGroup group;
    
    // some function that takes a list of nodes and connects them based off of proximity

    return group;
}

/*NodeGroup ConnectGroups(
    Genome& genome,
    GroupConnection& connection
)
{
    NodeGroup network;

    NodeGroup& from = genome.groups[connection.fromGroup];
    NodeGroup& to   = genome.groups[connection.toGroup];

    // 1. combine groups together into a larger network (make sure all connections reflects new local IDs)

    int fromOffset = 0;

    network.nodes = from.nodes;

    int toOffset = network.nodes.size();

    network.nodes.insert(
        network.nodes.end(),
        to.nodes.begin(),
        to.nodes.end()
    );

    for(const Connection& c : from.connections)
    {
        network.connections.push_back(c);
    }

    for(const Connection& c : to.connections)
    {
        Connection nc = c;

        nc.from += toOffset;
        nc.to += toOffset;

        network.connections.push_back(nc);
    }

    // 2. update all ports so that their local ID now reflects this larger network

    network.inputs = from.inputs;
    network.outputs = from.outputs;

    for(const Port& p : to.inputs)
    {
        Port np = p;

        for(int& id : np.nodeIDs)
        {
            id += toOffset;
        }

        network.inputs.push_back(np);
    }

    for(const Port& p : to.outputs)
    {
        Port np = p;

        for(int& id : np.nodeIDs)
        {
            id += toOffset;
        }

        network.outputs.push_back(np);
    }

    // 3. create connections between the node groups based off of the connection input

    Port& outPort = from.outputs[connection.fromPort];
    Port& inPort  = to.inputs[connection.toPort];

    for(int fromID : outPort.nodeIDs)
    {
        for(int toID : inPort.nodeIDs)
        {
            network.connections.push_back(
                Connection(
                    fromID,
                    toID + toOffset,
                    Random(),
                    network.nodes
                )
            );
        }
    }

    if(!connection.bidirectional) return network;

    for(int toID : inPort.nodeIDs)
    {
        for(int fromID : outPort.nodeIDs)
        {
            network.connections.push_back(
                Connection(
                    toID + toOffset,
                    fromID,
                    Random(),
                    network.nodes
                )
            );
        }
    }

    return network;
}*/

Network BakeGenome(const Genome& genome)
{
    NodeGroup baked;

    // group index -> first node in baked network
    std::unordered_map<int, int> groupOffsets;

    //
    // PASS 1
    // Merge all groups
    //
    for(int g = 0; g < genome.groups.size(); g++)
    {
        const NodeGroup& group = genome.groups[g];

        int offset = baked.nodes.size();

        groupOffsets[g] = offset;

        // copy nodes
        baked.nodes.insert(
            baked.nodes.end(),
            group.nodes.begin(),
            group.nodes.end()
        );

        // copy internal connections
        for(const Connection& c : group.connections)
        {
            Connection nc = c;

            nc.from += offset;
            nc.to += offset;

            baked.connections.push_back(nc);
        }
    }

    //
    // PASS 2
    // Connect ports
    //
    for(const GroupConnection& gc : genome.connections)
    {
        const Port& fromPort = genome.ports.at(gc.fromPort);
        const Port& toPort   = genome.ports.at(gc.toPort);

        int fromOffset = groupOffsets.at(fromPort.groupID);
        int toOffset   = groupOffsets.at(toPort.groupID);

        for(int fromNode : fromPort.nodeIDs)
        {
            for(int toNode : toPort.nodeIDs)
            {
                baked.connections.push_back(
                    Connection(
                        fromNode + fromOffset,
                        toNode + toOffset,
                        1.0f,   // weight: pure signal passthrough
                        0.0f,   // plasticity: no hebbian learning on wiring
                        baked.nodes,
                        gc.bidirectional,
                        1.0f
                    )
                );
            }
        }

        if(gc.bidirectional)
        {
            for(int toNode : toPort.nodeIDs)
            {
                for(int fromNode : fromPort.nodeIDs)
                {
                    baked.connections.push_back(
                        Connection(
                            toNode + toOffset,
                            fromNode + fromOffset,
                            1.0f,
                            0.0f,
                            baked.nodes,
                            1,
                            1.0f
                        )
                    );
                }
            }
        }
    }

    EaseNetworkToIdealDistance(baked, genome.idealDistance, 8, 0.75);
    ApplyDensityRepulsion(baked, genome.maxDensity, 16, 1.5);
    RecalculateAllConnectionDelays(baked);

    Network n = Network(baked);

    n.hormonesEffect = genome.hormonesEffect;

    return n;
}

void RotateNodeGroup(NodeGroup& g, float dir)
{
    float s = sin(dir);
    float c = cos(dir);

    for(Node& n : g.nodes)
    {

        float x = n.x * c - n.y * s;
        float y = n.x * s + n.y * c;

        n.x = SafeF(x);
        n.y = SafeF(y);
    }
}

void TranslateNodeGroup(NodeGroup& g, float x, float y)
{
    for(Node& n : g.nodes)
    {
        n.x += x;
        n.y += y;

        n.x = SafeF(n.x);
        n.y = SafeF(n.y);
    }
}

Genome CreateDefaultGenome()
{
    Genome genome;

    genome.groups = std::vector<NodeGroup>(10, NodeGroup());

    /*NodeGroup group1;
    NodeGroup group2;
    NodeGroup group3;
    NodeGroup group4;

    group1.nodes.push_back(Node(0, 1, 0, NodeType::Input));
    group1.nodes.push_back(Node(1, 1, Random(), NodeType::Port));
    group1.nodes.push_back(Node(0, 0, 0, NodeType::Input));
    group1.nodes.push_back(Node(1, 0, Random(), NodeType::Port));

    group1.connections.push_back(Connection(0,1,Random(), group1.nodes));
    group1.connections.push_back(Connection(2,3,Random(), group1.nodes));
    group1.connections.push_back(Connection(0,3,Random(), group1.nodes));
    group1.connections.push_back(Connection(2,1,Random(), group1.nodes));

    group1.connections.push_back(Connection(1,3,Random(), group1.nodes, 1)); // connections are monodirectional
    group1.connections.push_back(Connection(3,1,Random(), group1.nodes, 1)); // adding another one to make it bidirectional


    genome.groups.push_back(group1);

    genome.ports[10] = {0, {1,3}}; // right


    group2.nodes.push_back(Node(3, 1, Random(), NodeType::Port));
    group2.nodes.push_back(Node(4, 1, Random(), NodeType::Port));
    group2.nodes.push_back(Node(3, 0, Random(), NodeType::Port));
    group2.nodes.push_back(Node(4, 0, Random(), NodeType::Port));

    group2.connections.push_back(Connection(0,1,Random(), group2.nodes));
    group2.connections.push_back(Connection(2,3,Random(), group2.nodes));
    group2.connections.push_back(Connection(0,3,Random(), group2.nodes));
    group2.connections.push_back(Connection(2,1,Random(), group2.nodes));

    group2.connections.push_back(Connection(1,3,Random(), group2.nodes, 1));
    group2.connections.push_back(Connection(3,1,Random(), group2.nodes, 1));

    group2.connections.push_back(Connection(0,2,Random(), group2.nodes, 1));
    group2.connections.push_back(Connection(2,0,Random(), group2.nodes, 1));


    genome.groups.push_back(group2);

    genome.ports[20] = {1, {0,2}}; // left
    genome.ports[21] = {1, {2,3}}; // bottom
    genome.ports[22] = {1, {1,3}}; // right


    group3.nodes.push_back(Node(3, -3, 0, NodeType::Input));
    group3.nodes.push_back(Node(3, -2, Random(), NodeType::Port));
    group3.nodes.push_back(Node(4, -3, 0, NodeType::Input));
    group3.nodes.push_back(Node(4, -2, Random(), NodeType::Port));

    group3.connections.push_back(Connection(0,1,Random(), group3.nodes));
    group3.connections.push_back(Connection(2,3,Random(), group3.nodes));
    group3.connections.push_back(Connection(0,3,Random(), group3.nodes));
    group3.connections.push_back(Connection(2,1,Random(), group3.nodes));

    group3.connections.push_back(Connection(1,3,Random(), group3.nodes, 1)); // connections are monodirectional
    group3.connections.push_back(Connection(3,1,Random(), group3.nodes, 1)); // adding another one to make it bidirectional


    genome.groups.push_back(group3);

    genome.ports[30] = {2, {1,3}}; // top


    group4.nodes.push_back(Node(6, 1, Random(), NodeType::Port));
    group4.nodes.push_back(Node(7, 1, Random(), NodeType::Output));
    group4.nodes.push_back(Node(6, 0, Random(), NodeType::Port));
    group4.nodes.push_back(Node(7, 0, Random(), NodeType::Output));

    group4.connections.push_back(Connection(0,1,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(1,0,Random(), group4.nodes, 1));

    group4.connections.push_back(Connection(2,3,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(3,2,Random(), group4.nodes, 1));

    group4.connections.push_back(Connection(0,3,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(3,0,Random(), group4.nodes, 1));

    group4.connections.push_back(Connection(2,1,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(1,2,Random(), group4.nodes, 1));

    group4.connections.push_back(Connection(1,3,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(3,1,Random(), group4.nodes, 1));

    group4.connections.push_back(Connection(0,2,Random(), group4.nodes, 1));
    group4.connections.push_back(Connection(2,0,Random(), group4.nodes, 1));


    genome.groups.push_back(group4);

    genome.ports[40] = {3, {0,2}};*/ // left

    // inputs
        // 3 agent section
            // 0 vel + angular
                // 0-2
            // 1 pos
                // 3-4
            // 2 angle
                // 5-6
        // 7 target section
            // 4 closing vel
                // 7-8
            // 5 relative pos
                // 9-10
            // 6 relative angle
                // 11-12

    // 8 primary port

    // 9 outputs
        // thrust
            // 0
        // rot
            // 1

    // connections
        // all ports are 2 wide
        // ports are named with a two digit number
        // first digit is the node group
        // second digit is orientation (0 top, incrementing clockwise)

    /*
              0
              |
              v
        1 - > 3 < - 2
              |
              v
              8 < - > 9
              ^
              |
        4 - > 7 < - 5
              ^
              |
              6
    */

    genome.connections.push_back({02, 30, false});
    genome.connections.push_back({11, 33, false});
    genome.connections.push_back({23, 31, false});
    genome.connections.push_back({32, 80, false}); 

    genome.connections.push_back({70, 82, false});
    genome.connections.push_back({41, 73, false});
    genome.connections.push_back({53, 71, false});
    genome.connections.push_back({60, 72, false});

    genome.connections.push_back({81, 93, true});

    NodeGroup defaultInputGroup;

    defaultInputGroup.nodes.push_back(Node(0, 1, 0, NodeType::Input));
    defaultInputGroup.nodes.push_back(Node(1, 1, 0, NodeType::Input));
    defaultInputGroup.nodes.push_back(Node(0, 0, Random(), NodeType::Port));
    defaultInputGroup.nodes.push_back(Node(1, 0, Random(), NodeType::Port));

    defaultInputGroup.connections.push_back(Connection(0,2,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes));
    defaultInputGroup.connections.push_back(Connection(0,3,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes));

    defaultInputGroup.connections.push_back(Connection(1,2,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes));
    defaultInputGroup.connections.push_back(Connection(1,3,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes));

    defaultInputGroup.connections.push_back(Connection(2,3,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes, 1));
    defaultInputGroup.connections.push_back(Connection(3,2,Random(),Random() * 0.5 + 0.5, defaultInputGroup.nodes, 1));

    TranslateNodeGroup(defaultInputGroup, -0.5, -0.5);

    NodeGroup defaultTripleInputGroup;

    defaultTripleInputGroup.nodes.push_back(Node(-0.5, 1, 0, NodeType::Input));
    defaultTripleInputGroup.nodes.push_back(Node(0.5, 1, 0, NodeType::Input));
    defaultTripleInputGroup.nodes.push_back(Node(1.5, 1, 0, NodeType::Input));
    defaultTripleInputGroup.nodes.push_back(Node(0, 0, Random(), NodeType::Port));
    defaultTripleInputGroup.nodes.push_back(Node(1, 0, Random(), NodeType::Port));

    defaultTripleInputGroup.connections.push_back(Connection(0,3,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));
    defaultTripleInputGroup.connections.push_back(Connection(0,4,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));

    defaultTripleInputGroup.connections.push_back(Connection(1,3,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));
    defaultTripleInputGroup.connections.push_back(Connection(1,4,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));

    defaultTripleInputGroup.connections.push_back(Connection(2,3,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));
    defaultTripleInputGroup.connections.push_back(Connection(2,4,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes));

    defaultTripleInputGroup.connections.push_back(Connection(3,4,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes, 1));
    defaultTripleInputGroup.connections.push_back(Connection(4,3,Random(),Random() * 0.5 + 0.5, defaultTripleInputGroup.nodes, 1));

    TranslateNodeGroup(defaultTripleInputGroup, -0.5, -0.5);

    NodeGroup defaultConnectionGroup;

    defaultConnectionGroup.nodes.push_back(Node(0, 1, Random(), NodeType::Port));
    defaultConnectionGroup.nodes.push_back(Node(1, 1, Random(), NodeType::Port));
    defaultConnectionGroup.nodes.push_back(Node(0, 0, Random(), NodeType::Port));
    defaultConnectionGroup.nodes.push_back(Node(1, 0, Random(), NodeType::Port));

    defaultConnectionGroup.connections.push_back(Connection(0,1,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(0,2,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(0,3,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));

    defaultConnectionGroup.connections.push_back(Connection(1,0,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(1,2,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(1,3,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));

    defaultConnectionGroup.connections.push_back(Connection(2,0,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(2,1,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(2,3,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));

    defaultConnectionGroup.connections.push_back(Connection(3,0,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(3,1,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));
    defaultConnectionGroup.connections.push_back(Connection(3,2,Random(),Random() * 0.5 + 0.5, defaultConnectionGroup.nodes, 1));

    TranslateNodeGroup(defaultConnectionGroup, -0.5, -0.5);

    NodeGroup defaultOutputGroup;

    defaultOutputGroup.nodes.push_back(Node(0, 1, Random(), NodeType::Output));
    defaultOutputGroup.nodes.push_back(Node(1, 1, Random(), NodeType::Output));
    defaultOutputGroup.nodes.push_back(Node(0, 0, Random(), NodeType::Port));
    defaultOutputGroup.nodes.push_back(Node(1, 0, Random(), NodeType::Port));

    defaultOutputGroup.connections.push_back(Connection(0,1,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(0,2,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(0,3,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));

    defaultOutputGroup.connections.push_back(Connection(1,0,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(1,2,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(1,3,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));

    defaultOutputGroup.connections.push_back(Connection(2,0,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(2,1,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(2,3,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));

    defaultOutputGroup.connections.push_back(Connection(3,0,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(3,1,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));
    defaultOutputGroup.connections.push_back(Connection(3,2,Random(),Random() * 0.5 + 0.5, defaultOutputGroup.nodes, 1));

    TranslateNodeGroup(defaultOutputGroup, -0.5, -0.5);

    genome.groups[0] = defaultTripleInputGroup;
    TranslateNodeGroup(genome.groups[0], 3, 6);
    genome.ports[02] = {0, {3, 4}};


    genome.groups[1] = defaultInputGroup;
    RotateNodeGroup(genome.groups[1], PI/2);
    TranslateNodeGroup(genome.groups[1], 0, 3);
    genome.ports[11] = {1, {2, 3}};


    genome.groups[2] = defaultInputGroup;
    RotateNodeGroup(genome.groups[2], -PI/2);
    TranslateNodeGroup(genome.groups[2], 6, 3);
    genome.ports[23] = {2, {2, 3}};

    genome.groups[3] = defaultConnectionGroup;
    TranslateNodeGroup(genome.groups[3], 3, 3);
    genome.ports[30] = {3, {0,1}};
    genome.ports[31] = {3, {1,3}};
    genome.ports[32] = {3, {2,3}};
    genome.ports[33] = {3, {0,2}};


    genome.groups[8] = defaultConnectionGroup;
    TranslateNodeGroup(genome.groups[8], 3, 0);
    genome.ports[80] = {8, {0,1}};
    genome.ports[81] = {8, {1,3}};
    genome.ports[82] = {8, {2,3}};
    genome.ports[83] = {8, {0,2}};


    genome.groups[9] = defaultOutputGroup;
    RotateNodeGroup(genome.groups[9], -PI/2);
    TranslateNodeGroup(genome.groups[9], 6, 0);
    genome.ports[93] = {9, {2, 3}};


    genome.groups[7] = defaultConnectionGroup;
    TranslateNodeGroup(genome.groups[7], 3, -3);
    genome.ports[70] = {7, {0,1}};
    genome.ports[71] = {7, {1,3}};
    genome.ports[72] = {7, {2,3}};
    genome.ports[73] = {7, {0,2}};

    genome.groups[4] = defaultInputGroup;
    RotateNodeGroup(genome.groups[4], PI/2);
    TranslateNodeGroup(genome.groups[4], 0, -3);
    genome.ports[41] = {4, {2, 3}};

    genome.groups[5] = defaultInputGroup;
    RotateNodeGroup(genome.groups[5], -PI/2);
    TranslateNodeGroup(genome.groups[5], 6, -3);
    genome.ports[53] = {5, {2, 3}};

    genome.groups[6] = defaultInputGroup;
    RotateNodeGroup(genome.groups[6], PI);
    TranslateNodeGroup(genome.groups[6], 3, -6);
    genome.ports[60] = {6, {2, 3}};



    /*
        1 - > 2 -> 4
              ^
              |
              3
    */

    /*genome.connections.push_back({10, 20, false});
    genome.connections.push_back({30, 21, false});
    genome.connections.push_back({22, 40, true});*/

    genome.idealDistance = Random() + 1.5f;
    genome.maxDensity = Random() * 0.5f + 0.5f;

    genome.hormonesEffect.reinforcement = Random() * 0.5f + 0.5f;
    genome.hormonesEffect.connectionGain = Random() * 0.5f + 0.5f;
    genome.hormonesEffect.excitment = Random() * 0.5f + 0.5f;
    genome.hormonesEffect.exploration = Random() * 0.5f + 0.5f;

    return genome;
}

struct Agent
{
    double rotation = 0;
    double thrust = 0;

    float mass;
    float dryMass;
    float fuelMass;
    float fuel;
    float burnTime;
    float thrustForce;

    float angle = PI / 2;
    float x;
    float y;

    float xVel = 0;
    float yVel = 0;
    float aVel = 0;

    float xAcc = 0;
    float yAcc = 0;
    float aAcc = 0;

    float lastDist = 0;

    bool alive = true;

    //Agent(float X, float Y, float m, float f) : x(X), y(Y), mass(m), thrustForce(f) {};

    Agent(float X, float Y, float dry, float wet, float burn, float f) : x(SafeF(X)), y(SafeF(Y)), dryMass(SafeF(dry)), fuelMass(SafeF(wet)), fuel(SafeF(wet)), burnTime(SafeF(burn)), thrustForce(SafeF(f)) {
        mass = SafeF(dryMass + fuelMass, 1.0f);
        angle = SafeF(angle, 0.0f);
    };
};

struct Agents
{
    std::vector<double> angle;
    std::vector<double> thrust;

    std::vector<float> mass;
    std::vector<float> thrustForce;

    std::vector<float> x;
    std::vector<float> y;

    std::vector<float> xVel;
    std::vector<float> yVel;

    std::vector<float> lastDist;

    void AddAgent(const Agent& a)
    {
        angle.push_back(SafeD(a.angle));
        thrust.push_back(SafeD(a.thrust));

        mass.push_back(SafeF(a.mass));
        thrustForce.push_back(SafeF(a.thrustForce));

        x.push_back(SafeF(a.x));
        y.push_back(SafeF(a.y));

        xVel.push_back(SafeF(a.xVel));
        yVel.push_back(SafeF(a.yVel));

        lastDist.push_back(SafeF(a.lastDist));
    }

    Agents(void) {};

    Agents(const std::vector<Agent>& agents)
    {
        for(const Agent& a : agents)
        {
            AddAgent(a);
        }
    }
    
};

void UpdateAgent(Agent& agent, double dt)
{

    if(!agent.alive) return;

    double burnTimeSafe = agent.burnTime != 0.0 ? agent.burnTime : 1.0;
    agent.fuel -= agent.fuelMass * dt / burnTimeSafe;

    if(agent.fuel <= 0) agent.thrust = 0;

    agent.mass = SafeF(agent.dryMass + agent.fuel, 1.0f);

    agent.xAcc = 0;
    agent.yAcc = -9.8;
    agent.aAcc = 0;

    agent.angle = SafeF(agent.angle);
    agent.rotation = SafeD(agent.rotation);

    double massSafe = agent.mass != 0.0f ? agent.mass : 1.0;
    //agent.aVel += agent.rotation * (agent.thrustForce / 2) / massSafe * dt;

    double thrustAcc = 0.0;
    if (IsFiniteD(agent.thrust) && IsFiniteF(agent.thrustForce))
        thrustAcc = (agent.thrust * agent.thrustForce) / massSafe;

    agent.xAcc += cos(agent.angle) * thrustAcc;
    agent.yAcc += sin(agent.angle) * thrustAcc;

    double xVel = agent.xVel;
    double yVel = agent.yVel;
    double speed = sqrt(xVel * xVel + yVel * yVel);

    if (speed > 1e-6)
    {
        // Air resistance (quadratic drag)
        const double dragCoefficient = 0.03;
        double dragFactor = dragCoefficient * speed;
        agent.xAcc -= xVel * dragFactor / massSafe;
        agent.yAcc -= yVel * dragFactor / massSafe;

        // Stability fins: extra drag on lateral motion and torque from fin deflection.
        const double lateralDragCoefficient = 0.4;
        const double maxFinDeflection = Degrees(45);
        const double finTorqueGain = 0.002;
        const double cpOffset = 1.0; // center of pressure is 1 meter behind center of mass

        double heading = agent.angle;
        double finDeflection = agent.rotation;
        if (finDeflection < -1.0) finDeflection = -1.0;
        else if (finDeflection > 1.0) finDeflection = 1.0;
        double finAngle = finDeflection * maxFinDeflection;

        double rightX = -sin(heading);
        double rightY = cos(heading);
        double lateralVel = xVel * rightX + yVel * rightY;

        double finDragFactor = 1.0 + fabs(finAngle) / maxFinDeflection;
        double lateralForce = -lateralDragCoefficient * lateralVel * finDragFactor;
        agent.xAcc += lateralForce * rightX / massSafe;
        agent.yAcc += lateralForce * rightY / massSafe;

        double velocityDir = atan2(yVel, xVel);
        double headingError = NormalizeAngle(velocityDir - heading);

        const double baseStability = 0.15;
        const double finStabilityScale = 0.5;
        const double finControlTorqueGain = 0.0015;
        //double finStability = baseStability + finStabilityScale * (fabs(finAngle) / maxFinDeflection);
        double finStability = baseStability;
        double controlTorque = finAngle * speed * speed * finControlTorqueGain;
        double stabilityTorque = headingError * finStability * cpOffset * speed * speed * finTorqueGain;
        agent.aAcc += controlTorque + stabilityTorque;
    }

    agent.xVel += SafeF((float)(agent.xAcc * dt));
    agent.yVel += SafeF((float)(agent.yAcc * dt));
    agent.aVel += SafeF((float)(agent.aAcc * dt));

    agent.x += SafeF(agent.xVel * (float)dt);
    agent.y += SafeF(agent.yVel * (float)dt);
    agent.angle += SafeF(agent.aVel * (float)dt);

    agent.x = SafeF(agent.x);
    agent.y = SafeF(agent.y);
    agent.xVel = SafeF(agent.xVel);
    agent.yVel = SafeF(agent.yVel);
    agent.angle = SafeF(agent.angle);
    agent.aVel = SafeF(agent.aVel);

    //if(agent.y < -10) agent.alive = false;

    //std::cout << dt << "\n";
}

void UpdateAgent(    
    double& angle,
    double& thrust,

    float& mass,
    float& thrustForce,

    float& x,
    float& y,

    float& xVel,
    float& yVel,
    
    double dt)
{
    double xAcc = 0;
    double yAcc = -9.8;

    if (!IsFiniteF(mass) || mass == 0.0f)
        mass = 1.0f;

    double thrustAcc = 0.0;
    if (IsFiniteD(thrust) && IsFiniteF(thrustForce))
        thrustAcc = (thrust * thrustForce) / mass;

    xAcc += cos(angle) * thrustAcc;
    yAcc += sin(angle) * thrustAcc;

    xVel += SafeF((float)(xAcc * dt));
    yVel += SafeF((float)(yAcc * dt));

    x += SafeF(xVel * (float)dt);
    y += SafeF(yVel * (float)dt);

    x = SafeF(x);
    y = SafeF(y);
    xVel = SafeF(xVel);
    yVel = SafeF(yVel);

    //std::cout << dt << "\n";
}

// Calculate minimum distance between two moving objects treated as line segments over time dt
float MinDistanceBetweenSegments(
    float p1x, float p1y, float v1x, float v1y,  // agent position and velocity
    float p2x, float p2y, float v2x, float v2y,  // missile position and velocity
    float dt)
{
    // End points of trajectory segments
    float a1x = p1x, a1y = p1y;
    float a2x = p1x + v1x * dt, a2y = p1y + v1y * dt;
    
    float b1x = p2x, b1y = p2y;
    float b2x = p2x + v2x * dt, b2y = p2y + v2y * dt;
    
    // Direction vectors along each segment
    float d1x = a2x - a1x, d1y = a2y - a1y;
    float d2x = b2x - b1x, d2y = b2y - b1y;
    
    // Vector from a1 to b1
    float dx = b1x - a1x, dy = b1y - a1y;
    
    // Compute coefficients for the distance minimization
    float a = d1x * d1x + d1y * d1y;
    float b = d1x * d2x + d1y * d2y;
    float c = d2x * d2x + d2y * d2y;
    float d = d1x * dx + d1y * dy;
    float e = d2x * dx + d2y * dy;
    
    float denom = a * c - b * b;
    
    float t = 0.0f, s = 0.0f;
    
    if (denom < 1e-6f) {
        // Lines are parallel
        t = 0.0f;
        s = (c > 1e-6f) ? (e / c) : 0.0f;
    } else {
        t = (b * e - c * d) / denom;
        s = (a * e - b * d) / denom;
    }
    
    // Clamp to segment bounds [0, 1]
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    if (s < 0.0f) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    
    // Find closest points on each segment
    float cpx1 = a1x + t * d1x;
    float cpy1 = a1y + t * d1y;
    float cpx2 = b1x + s * d2x;
    float cpy2 = b1y + s * d2y;
    
    // Calculate distance
    float distx = cpx2 - cpx1;
    float disty = cpy2 - cpy1;
    
    return std::sqrt(distx * distx + disty * disty);
}

// Check collision between agent and missile, returns true if collided
bool CheckCollision(Agent& agent, Agent& missile, float& score, float dt)
{
    float minDist = MinDistanceBetweenSegments(
        agent.x, agent.y, -agent.xVel, -agent.yVel,
        missile.x, missile.y, -missile.xVel, -missile.yVel,
        dt);

    if(minDist < 15)
    {
        score += (15 - minDist) * 50 * dt;
    }

    if(minDist < 10)
    {
        score += (10 - minDist) * 500 * dt;
    }
    
    if (minDist < 0.3) {
        agent.alive = false;
        score += 100000;
        return true;
    }

    
    
    return false;
}

void Update(Network& network, Agent& agent, float& score, Agent& target, double generationTime, double dt, bool profile = false)
{
    if(!agent.alive) return;

    // inputs
        //  agent section
            //  vel + angular
                // 0-2
            //  pos
                // 3-4
            //  angle
                // 5-6
        //  target section
            //  closing vel
                // 7-8
            //  relative pos
                // 9-10
            //  relative angle
                // 11-12
    
    // agent section

    network.nodes.current[network.inputList[0]] = SafeF(agent.xVel / 30.0f);
    network.nodes.current[network.inputList[1]] = SafeF(agent.yVel / 30.0f);
    network.nodes.current[network.inputList[2]] = SafeF(agent.aVel / 10.0f);

    network.nodes.current[network.inputList[3]] = SafeF((agent.x - 500.0f) / 250.0f);
    network.nodes.current[network.inputList[4]] = SafeF(agent.y / 250.0f);

    network.nodes.current[network.inputList[5]] = SafeF(sin(agent.angle));
    network.nodes.current[network.inputList[6]] = SafeF(cos(agent.angle));

    // target section

    network.nodes.current[network.inputList[7]] = SafeF((target.xVel - agent.xVel) / 50.0f);
    network.nodes.current[network.inputList[8]] = SafeF((target.yVel - agent.yVel) / 50.0f);

    network.nodes.current[network.inputList[9]] = SafeF((target.x - agent.x) / 500.0f);
    network.nodes.current[network.inputList[10]] = SafeF((target.y - agent.y) / 500.0f);

    float dir = VDir({SafeF(target.x - agent.x), SafeF(target.y - agent.y)});

    network.nodes.current[network.inputList[11]] = SafeF(sin(dir));
    network.nodes.current[network.inputList[12]] = SafeF(cos(dir));

    /*network.nodes.current[network.inputList[0]] = (agent.x - targetX) / 25;
    network.nodes.current[network.inputList[1]] = (agent.y - targetY) / 25;

    network.nodes.current[network.inputList[2]] = agent.xVel / 25;
    network.nodes.current[network.inputList[3]] = agent.yVel / 25;*/

    if(profile)
    {
        auto start = std::chrono::high_resolution_clock::now();
        RunNN(network, true);
        auto end = std::chrono::high_resolution_clock::now();
        auto time = end - start;
        //std::cout << "Network: " << time << "\n";
    }else{
        RunNN(network);
    }
    

    // outputs
        // thrust
            // 0
        // rot
            // 1

    agent.thrust = SafeD(network.nodes.current[network.outputList[0]] * 0.5 + 0.5);
    agent.rotation = SafeD(network.nodes.current[network.outputList[1]]);

    if(generationTime < 0.5 && agent.y < -9)
    {
        agent.thrust = 1;
        agent.rotation = 0;
    }

    if(profile)
    {
        auto start = std::chrono::high_resolution_clock::now();
        UpdateAgent(agent, dt);
        auto end = std::chrono::high_resolution_clock::now();
        auto time = end - start;
        //std::cout << "Agent: " << time << "\n";
    }else{
        UpdateAgent(agent, dt);
    }
    

    if(agent.y < -10)
    {
        agent.alive = false;
        score -= 1000;
    }

    CheckCollision(agent, target, score, dt);

    float d = dist(agent.x, agent.y, target.x, target.y);
    float dPrev = agent.lastDist;

    float dx = target.x - agent.x;
    float dy = target.y - agent.y;
    float distCurrent = sqrtf(dx * dx + dy * dy);
    float invDist = distCurrent > 1e-6f ? 1.0f / distCurrent : 0.0f;
    float ux = dx * invDist;
    float uy = dy * invDist;

    float agentAlong = agent.xVel * ux + agent.yVel * uy; // positive when agent moves toward target
    float targetAlong = target.xVel * ux + target.yVel * uy; // positive when target moves away from agent

    float agentClosing = max(0.0f, agentAlong * (float)dt);
    float targetClosing = max(0.0f, -targetAlong * (float)dt);
    float closingShare = (agentClosing + targetClosing) > 1e-6f
        ? agentClosing / (agentClosing + targetClosing)
        : 0.0f;

    float distanceDelta = dPrev - d;
    float distanceReward = distanceDelta > 0.0f
        ? distanceDelta * closingShare
        : distanceDelta;

    score += 25.0 / (1.0 + d*d) * dt;
    score += distanceReward * 100;

    score += 15 * dt;

    float reward = distanceReward; // rewards distance progress attributed to the agent
    reward *= 2; // heavily rewards that
    reward += agent.yVel / 35; // rewards not going to the ground
    float fuel = agent.fuel / agent.fuelMass;
    float panic = 1 - ((agent.y + 10) / 10); // distance to ground... I guess???
    panic = max(panic, 0);

    Hormones& h = network.hormones;

    h.Decay(dt);

    h.reinforcement += reward - (panic / 5);
    h.connectionGain += panic;
    h.excitment += fuel * 2 - 1 + (panic / 2);
    h.exploration += -reward + (panic / 3);

    h.Normalize();

    agent.lastDist = d;   
}

void RecalculateNodeConnectionDelays(
    Genome& genome,
    int nodeGroupID,
    int localNodeID)
{
    NodeGroup& group = genome.groups[nodeGroupID];

    for (Connection& c : group.connections)
    {
        if (c.from == localNodeID || c.to == localNodeID)
        {
            Node& f = group.nodes[c.from];
            Node& t = group.nodes[c.to];

            c.delay = ceil(dist(f.x, f.y, t.x, t.y) * 5.0f);
            c.ringLength = c.delay + 1;

            // IMPORTANT: resizing is needed if delay changes
            // (otherwise you risk out-of-bounds later in RunNN)
        }
    }
}

void RecalculateNodeConnectionDelays(
    NodeGroup& group,
    int localNodeID)
{

    for (Connection& c : group.connections)
    {
        if (c.from == localNodeID || c.to == localNodeID)
        {
            Node& f = group.nodes[c.from];
            Node& t = group.nodes[c.to];

            c.delay = ceil(dist(f.x, f.y, t.x, t.y) * 5.0f);
            c.ringLength = c.delay + 1;

            // IMPORTANT: resizing is needed if delay changes
            // (otherwise you risk out-of-bounds later in RunNN)
        }
    }
}

void DeleteNode(NodeGroup& group, int removeID)
{
    int oldSize = group.nodes.size();

    // 1. Build mapping
    std::vector<int> remap(oldSize);

    int shift = 0;
    for (int i = 0; i < oldSize; i++)
    {
        if (i == removeID)
        {
            remap[i] = -1; // deleted
            shift = 1;
        }
        else
        {
            remap[i] = i - shift;
        }
    }

    group.nodes.erase(group.nodes.begin() + removeID);

    std::vector<Connection> newConnections;

    for (Connection& c : group.connections)
    {
        int f = c.from;
        int t = c.to;

        // drop connections involving deleted node
        if (f == removeID || t == removeID)
            continue;

        // remap indices
        c.from = remap[f];
        c.to   = remap[t];

        newConnections.push_back(c);
    }

    group.connections = std::move(newConnections);
}

inline bool ConnectionExists(int fromID, int toID, const NodeGroup& group)
{
    const auto& conns = group.connections;

    for (int i = 0; i < conns.size(); i++)
    {
        if (conns[i].from == fromID && conns[i].to == toID)
            return true;
    }

    return false;
}

inline bool NodeHasInput(const NodeGroup& group, int nodeID)
{
    for (const Connection& c : group.connections)
    {
        if (c.to == nodeID)
            return true;
    }

    return false;
}

inline bool NodeHasOutput(const NodeGroup& group, int nodeID)
{
    for (const Connection& c : group.connections)
    {
        if (c.from == nodeID)
            return true;
    }

    return false;
}

inline bool NodeHasAnyConnection(const NodeGroup& group, int nodeID)
{
    return NodeHasInput(group, nodeID) || NodeHasOutput(group, nodeID);
}

inline bool IsValidConnectionTarget(int toID, const NodeGroup& group)
{
    return group.nodes[toID].type != NodeType::Input;
}

inline bool WouldOrphanNodeAfterConnectionRemoval(const NodeGroup& group, int connIndex)
{
    const Connection& c = group.connections[connIndex];
    int fromID = c.from;
    int toID = c.to;

    bool fromHasAny = false;
    bool toHasAny = false;

    for (int i = 0; i < group.connections.size(); i++)
    {
        if (i == connIndex)
            continue;

        const Connection& other = group.connections[i];

        if (other.from == fromID || other.to == fromID)
            fromHasAny = true;

        if (other.from == toID || other.to == toID)
            toHasAny = true;

        if (fromHasAny && toHasAny)
            break;
    }

    if (!fromHasAny || !toHasAny)
        return true;

    if (group.nodes[fromID].type == NodeType::Input)
    {
        bool fromHasOutput = false;

        for (int i = 0; i < group.connections.size(); i++)
        {
            if (i == connIndex)
                continue;

            if (group.connections[i].from == fromID)
            {
                fromHasOutput = true;
                break;
            }
        }

        if (!fromHasOutput)
            return true;
    }

    if (group.nodes[toID].type == NodeType::Input)
    {
        bool toHasOutput = false;

        for (int i = 0; i < group.connections.size(); i++)
        {
            if (i == connIndex)
                continue;

            if (group.connections[i].from == toID)
            {
                toHasOutput = true;
                break;
            }
        }

        if (!toHasOutput)
            return true;
    }

    return false;
}

inline void MutateDebugLog(const char* reason)
{
    //std::cout << "[Mutate] skipped: " << reason << "\n";
}

inline bool WouldOrphanNodeAfterNodeDeletion(const NodeGroup& group, int removeID)
{
    int oldSize = group.nodes.size();
    std::vector<bool> hasInput(oldSize, false);
    std::vector<bool> hasOutput(oldSize, false);

    for (const Connection& c : group.connections)
    {
        if (c.from == removeID || c.to == removeID)
            continue;

        hasOutput[c.from] = true;
        hasInput[c.to] = true;
    }

    for (int i = 0; i < oldSize; i++)
    {
        if (i == removeID)
            continue;

        if (!hasInput[i] && !hasOutput[i])
            return true;

        if (group.nodes[i].type == NodeType::Input && !hasOutput[i])
            return true;
    }

    return false;
}

float Softclamp(float v, float r = 3.0f)
{
    return r * tanh(v / r);
}

void Mutate(Genome& genome, float strength)
{
    int minimumNodes = 3;
    int minimumConnections = 3;

    for(NodeGroup& group : genome.groups)
    {
        float centerX = 0.0f;
        float centerY = 0.0f;

        for(int node = 0; node < group.nodes.size(); node++)
        {
            Node& n = group.nodes[node];
            n.bias += Random() * strength;
            n.bias = Softclamp(n.bias);

            if(Random() * 0.5 + 0.5 < 0.15) // 15% change to move node
            {
                n.x += Random() * strength;
                n.y += Random() * strength;
                RecalculateNodeConnectionDelays(group, node);
            }

            //std::cout << "adding center sum" << "\n";
            centerX += n.x;
            centerY += n.y;
        }

        centerX /= group.nodes.size();
        centerY /= group.nodes.size();

        for(Connection& c : group.connections)
        {
            c.weight += Random() * strength;
            c.weight = Softclamp(c.weight);

            c.plasticity += Random() * strength * 0.5f;
            c.plasticity = Softclamp(c.plasticity);

            c.rigidity += Random() * strength * 0.5f;
            c.rigidity = Softclamp(c.rigidity);
        }

        

        //nodes

        if(Random() * 0.5 + 0.5 < 0.01) // 1% chance to delete node
        {
            std::uniform_int_distribution<int> nodePick(0, group.nodes.size() - 1);
            
            int pick = nodePick(rng);

            if(group.nodes[pick].type == NodeType::Normal && group.nodes.size() > minimumNodes)
            {
                if (!WouldOrphanNodeAfterNodeDeletion(group, pick))
                {
                    DeleteNode(group, pick);
                    //std::cout << "removed node!" << "\n";
                }
                else
                {
                    MutateDebugLog("node deletion would orphan remaining nodes");
                }
            }
        }

        if(Random() * 0.5 + 0.5 < 0.01) // 1% chance to add node
        {
            std::uniform_int_distribution<int> nodePick(0, group.nodes.size() - 1);

            int fromID = 0;
            int toID = 0;
            bool valid = false;

            for (int attempt = 0; attempt < 8; attempt++)
            {
                fromID = nodePick(rng);
                toID = nodePick(rng);

                if (fromID != toID && IsValidConnectionTarget(toID, group))
                {
                    valid = true;
                    break;
                }
            }

            if (valid)
            {
                group.nodes.push_back(
                    Node(
                        centerX + (Random() * 3), centerY + (Random() * 3),
                        Random()
                    )
                );

                int newNodeID = group.nodes.size() - 1;

                group.connections.push_back(
                    Connection(
                        fromID,
                        newNodeID,
                        Random(),
                        Random(),
                        group.nodes
                    )
                );
                group.connections.push_back(
                    Connection(
                        newNodeID,
                        toID,
                        Random(),
                        Random(),
                        group.nodes
                    )
                );

                //std::cout << "added node!" << "\n";
            }
            else
            {
                MutateDebugLog("new node addition could not find a valid non-input connection target");
            }
        }

        // connections

        if(Random() * 0.5 + 0.5 < 0.05) // 5% chance to remove a connection
        {
            std::uniform_int_distribution<int> connectionPick(0, group.connections.size() - 1);

            int removeID = connectionPick(rng);

            if(group.connections.size() > minimumConnections)
            {
                if (!WouldOrphanNodeAfterConnectionRemoval(group, removeID))
                {
                    group.connections.erase(group.connections.begin() + removeID);
                    //std::cout << "removed connection!" << "\n";
                }
                else
                {
                    MutateDebugLog("connection removal would orphan a node");
                }
            }
        }

        if(Random() * 0.5 + 0.5 < 0.05) // 5% chance to add a connection
        {
            std::uniform_int_distribution<int> nodePick(0, group.nodes.size() - 1);

            int fromID = 0;
            int toID = 0;
            bool valid = false;

            for (int attempt = 0; attempt < 8; attempt++)
            {
                fromID = nodePick(rng);
                toID = nodePick(rng);

                if (fromID != toID && IsValidConnectionTarget(toID, group) && !ConnectionExists(fromID, toID, group))
                {
                    valid = true;
                    break;
                }
            }

            if (valid)
            {
                group.connections.push_back(
                    Connection(
                        fromID, toID,
                        Random(),
                        Random(),
                        group.nodes
                    )
                );

                //std::cout << "added connection!" << "\n";
            }
            else
            {
                MutateDebugLog("connection add skipped because target was invalid or already exists");
            }
        }

        // after mutating topology, ease and repulse the node group

        EaseNetworkToIdealDistance(group, genome.idealDistance);
        ApplyDensityRepulsion(group, genome.maxDensity);
    }

    if (Random() * 0.5 + 0.5 < 0.05f)
    {
        genome.idealDistance += Random() * strength;
        genome.idealDistance = genome.idealDistance < 0.05f ? 0.05f : genome.idealDistance;
    }

    if (Random() * 0.5 + 0.5 < 0.05f)
    {
        genome.maxDensity += Random() * strength * 0.75f;
        if (genome.maxDensity < 0.01f)
            genome.maxDensity = 0.01f;
        if (genome.maxDensity > genome.idealDistance * 0.9f)
            genome.maxDensity = genome.idealDistance * 0.9f;
    }

    genome.hormonesEffect.reinforcement += Random() * strength * 0.5f;
        genome.hormonesEffect.reinforcement = Softclamp(genome.hormonesEffect.reinforcement);
    genome.hormonesEffect.connectionGain += Random() * strength * 0.5f;
        genome.hormonesEffect.connectionGain = Softclamp(genome.hormonesEffect.connectionGain);
    genome.hormonesEffect.excitment += Random() * strength * 0.5f;
        genome.hormonesEffect.excitment = Softclamp(genome.hormonesEffect.excitment);
    genome.hormonesEffect.exploration += Random() * strength * 0.5f;
        genome.hormonesEffect.exploration = Softclamp(genome.hormonesEffect.exploration);
}

struct Population
{
    std::vector<Genome> genomes;
    std::vector<Network> bakedNetworks;
    std::vector<float> scores;
};

void NextGeneration(
    Population& population,
    int eliteCount,
    float mutationStrength)
{

    int popSize = population.bakedNetworks.size();

    // ---- 1. pair indices with scores ----
    std::vector<int> idx(popSize);
    for (int i = 0; i < popSize; i++) idx[i] = i;

    std::sort(idx.begin(), idx.end(),
        [&](int a, int b)
        {
            return population.scores[a] > population.scores[b]; // higher = better
        });

    // ---- 2. keep elites ----
    Population newPop;
    newPop.genomes.reserve(popSize);
    newPop.bakedNetworks.reserve(popSize);

    for (int i = 0; i < eliteCount - 1; i++)
    {
        newPop.bakedNetworks.push_back(BakeGenome(population.genomes[idx[i]]));
        newPop.genomes.push_back(population.genomes[idx[i]]);
    }

    // guarantee that leader gets a child along with going to the next generation itself

    Genome child = newPop.genomes[0];
    Mutate(child, mutationStrength);
    newPop.genomes.push_back(child);
    newPop.bakedNetworks.push_back(BakeGenome(child));

    // ---- 3. fill rest with mutated copies ----
    std::uniform_int_distribution<int> elitePick(0, eliteCount - 1);

    for (int i = eliteCount; i < popSize - 1; i++)
    {
        Genome child = newPop.genomes[elitePick(rng)];
        Mutate(child, mutationStrength);
        newPop.genomes.push_back(child);
        newPop.bakedNetworks.push_back(BakeGenome(child));
    }

    // add a single agent that's completely random!
    Genome stranger = CreateDefaultGenome();
    for(int i = 0; i < 5; i++)
    {
        Mutate(stranger, Random() + 1.0f);
    }
    newPop.genomes.push_back(stranger);
    newPop.bakedNetworks.push_back(BakeGenome(stranger));

    population.genomes = std::move(newPop.genomes);
    population.bakedNetworks = std::move(newPop.bakedNetworks);
    
    std::cout << population.scores[0] << "\n";

    population.scores = std::vector<float>(popSize, 0.0f);
}



void UpdateMissile(Agent& missile, double dt)
{
    missile.thrust = 1;

    if(missile.y > -9)
    {
        float rot = Degrees(15);
        float rotFactor = 1;

        // launch

        float deltaR = missile.angle - rot;
        rotFactor = max(10.0f-fabs(missile.y), 0.05f);

        // cruise

        if(missile.x > 50 || missile.angle < 0)
        {
            rotFactor = 0.5f;
            rot = 0.0f;

            if(missile.yVel < 0)
            {
                rot = Degrees(25);

                rotFactor = fabs(missile.yVel) / 15;

                
            }

            deltaR = missile.angle - rot;
        }

        if(deltaR > 0)
        {
            missile.rotation = -rotFactor;
        }else{
            missile.rotation = rotFactor;
        }
    }

    // target

    if(missile.x > 250)
    {
        missile.thrust = 0;
        missile.rotation = 0;

        double dir = atan2(-10 - missile.y, 505 - missile.x);

        double angleDif = missile.angle - dir;

        double velDir = VDir({missile.xVel, missile.yVel});

        double velDif = velDir - dir;

        double totalDif = (velDif / 2) + angleDif;

        //std::cout << velDif << "\n";

        float rot = Degrees(25);
        
        if(velDif > 0.0)
        {
            rot = Degrees(-80);
        }

        //std::cout << rot << "\n";

        float deltaR = missile.angle - rot;

        float rotFactor = std::fabs(totalDif / tPI);

        if(totalDif > 0)
        {
            missile.rotation = -rotFactor;
        }else{
            missile.rotation = rotFactor;
        }

        if(fabs(deltaR) < 2.0 && missile.x > 300) missile.thrust = 1.0f - (fabs(deltaR) / 4.0f);
    }

    UpdateAgent(missile, dt);

    if(missile.y < -10)
    {
        missile.alive = false;
    }
}

void DrawAgent(Agent& agent, Renderer& renderer, float alpha = 1.0f)
{
    if(agent.alive)
    {
        renderer.SetState(0,-25);
        renderer.DrawCircle(
            12,
            {{agent.x, agent.y},
            {0.15, 0.15},
            0},
            {0.5,0.5,0.5,alpha}
        );
        renderer.SetState(0,-26);
        renderer.DrawVector(
            {agent.x, agent.y},
            {agent.xVel / 9.8f, agent.yVel / 9.8f},
            0.05,
            {1,0,0,alpha}
        );

        float thrustAcc = agent.thrust * agent.thrustForce / agent.mass;

        renderer.DrawVector(
            {agent.x, agent.y},
            {static_cast<float>(cos(agent.angle)), static_cast<float>(sin(agent.angle))},
            0.05,
            {0,0,0,alpha}
        );

        renderer.DrawVector(
            {agent.x + static_cast<float>(cos(agent.angle)), agent.y + static_cast<float>(sin(agent.angle))},
            {static_cast<float>(cos(agent.angle + PI/2) * agent.aVel), static_cast<float>(sin(agent.angle + PI/2) * agent.aVel)},
            0.05,
            {1,0,0,alpha}
        );

        renderer.DrawVector(
            {agent.x + static_cast<float>(cos(agent.angle) * 0.9), agent.y + static_cast<float>(sin(agent.angle) * 0.9)},
            {static_cast<float>(cos(agent.angle + PI/2) * agent.aAcc), static_cast<float>(sin(agent.angle + PI/2) * agent.aAcc)},
            0.05,
            {0,1,0,alpha}
        );

        renderer.DrawVector(
            {agent.x, agent.y},
            {static_cast<float>(agent.xAcc) / 9.8f, static_cast<float>(agent.yAcc) / 9.8f},
            0.05,
            {0,0.5,0,alpha}
        );

        renderer.DrawVector(
            {agent.x, agent.y},
            {static_cast<float>(cos(agent.angle) * thrustAcc / 9.8), static_cast<float>(sin(agent.angle) * thrustAcc / 9.8)},
            0.05,
            {0,1,0,alpha}
        );
    }else{
        renderer.SetState(0,250);
        renderer.DrawCircle(
            6,
            {{agent.x, agent.y},
            {0.15, 0.15},
            0},
            {0.75,0.1,0.1,alpha * 0.5f}
        );
    }
}

/********************************************************************************************************************************************/
/****************************************************************** MAIN ********************************************************************/
/********************************************************************************************************************************************/

int main()
{
    SetResourcePath("assets");

    // Initialize GLFW
    if (!glfwInit())
    {
        std::cout << "Failed to initialize GLFW\n";
        return -1;
    }

    // Tell GLFW which OpenGL version we want
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);

    // Use modern OpenGL
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    // anti aliasing
    glfwWindowHint(GLFW_SAMPLES, 4);

    Screen screen;
    screen.dimensions = {
        800,
        600
    };

    // Create window
    GLFWwindow* window = glfwCreateWindow(
        screen.dimensions.x,
        screen.dimensions.y,
        "LGDL Window",
        nullptr,
        nullptr
    );

    // Check if window creation failed
    if (!window)
    {
        std::cout << "Failed to create window\n";

        glfwTerminate();

        return -1;
    }

    // Make OpenGL context current
    glfwMakeContextCurrent(window);

    if (!LGDL::Initialize((void*)glfwGetProcAddress))
    {
        std::cout << "Failed to initialize LGDL/OpenGL\n";
        return -1;
    }

    LGDL::SetViewport(screen.dimensions.x, screen.dimensions.y);

    InputState inputState;
    glfwSetWindowUserPointer(window, &inputState);
    glfwSetKeyCallback(window, KeyCallback);

    // Initialize LGDL

    Renderer renderer;

    Camera camera;
    camera.position = {500,-3};
    camera.zoom = 0.05;
    camera.aspectRatio = screen.dimensions.x / screen.dimensions.y;

    renderer.Initialize();

    Texture tex = LoadTexture("fonts/Roboto/Roboto Bitmap.png");
    Font font = CreateFont("fonts/Roboto/Roboto Bitmap.json", tex);
    renderer.renderTargets[5].instanceBatch.texture = tex;
    renderer.renderTargets[15].instanceBatch.texture = tex;

    // basic runtime stuff

    float lastFrameTime = 0;
    float smoothedDt = 0;
    float accumulatedTime = 0;

    float zoomInput = 0;
    Vec2 panInput = {0,0};

    /*********************** VARIABLES FOR NN TESTING **************************/

    int viewType = 1;
    double dt = 1.0/60.0;
    int substeps = 4;
    float substepTime = 0;

    float simSpeed = 2.5;
    float targetSimSpeed = 2.5;
    int maxSteps = 32;
    
    int generation = 0;
    float generationTime = 0;
    float generationDuration = 15.0f;

    /*std::vector<Node> nodes;
    std::vector<Connection> connections;

    nodes.push_back(Node(0, 1, 0.1));
    nodes.push_back(Node(1, 1.5, 0.5));
    nodes.push_back(Node(0, 0, -0.1));
    nodes.push_back(Node(1, 0, -0.5));
    nodes.push_back(Node(-0.75, 0.75, 0, true));
    nodes.push_back(Node(3.5, 1.5, -0.1));
    nodes.push_back(Node(1.25, -0.5, 0.1));

    connections.push_back(Connection(0, 1, 0.25, nodes));
    connections.push_back(Connection(1, 2, 1, nodes));
    connections.push_back(Connection(0, 2, -1, nodes));
    connections.push_back(Connection(2, 3, -0.5, nodes));
    connections.push_back(Connection(4, 0, 1, nodes));
    connections.push_back(Connection(2, 5, -0.25, nodes));
    connections.push_back(Connection(5, 3, 0.75, nodes));
    connections.push_back(Connection(3, 6, 1, nodes));*/

    int amountOfAgents = 30;
    int viewedAgent = 0;

    Population population;
    population.genomes.reserve(amountOfAgents);
    population.bakedNetworks.reserve(amountOfAgents);
    population.scores.reserve(amountOfAgents);

    for(int i = 0; i < amountOfAgents; i++)
    {
        population.genomes.push_back(CreateDefaultGenome());
        population.bakedNetworks.push_back(BakeGenome(population.genomes[i]));
    }

    population.scores = std::vector<float>(amountOfAgents, 0.0f);

    std::vector<Agent> agents;
    agents.reserve(amountOfAgents);
    for (int i = 0; i < amountOfAgents; i++)
    {
        agents.emplace_back(500, -10, 5, 15, 20, 500);
        agents[i].lastDist = 500;
    }
        

    Agent missile = Agent(0, -10, 5, 15, 20, 500);

    bool firstFrame = true;

    int framesAfterNewGen = 0;
    int lagFrames = 0;

    Vec2 networkTopRight;

    networkTopRight = Vec2(-1e9f);
    for (int n = 0; n < population.bakedNetworks[viewedAgent].nodes.x.size(); ++n) {
        networkTopRight.x = max(networkTopRight.x, population.bakedNetworks[viewedAgent].nodes.x[n]);
        networkTopRight.y = max(networkTopRight.y, population.bakedNetworks[viewedAgent].nodes.y[n]);
    }

    // Main loop
    while (!glfwWindowShouldClose(window))
    {
        auto frameStart = std::chrono::high_resolution_clock::now();

        inputState.ResetEdges();
        glfwPollEvents();

        auto pollEvents = std::chrono::high_resolution_clock::now();

        auto time = pollEvents - frameStart;

        //std::cout << "Poll Events: " << time << "\n";

        // runtime variables

        float currentFrameTime = glfwGetTime();

        float deltaTime = currentFrameTime - lastFrameTime;

        deltaTime *= simSpeed;

        framesAfterNewGen++;

        if(firstFrame)
        {
            deltaTime = 0.001;
            firstFrame = false;
        }

        if(framesAfterNewGen > 150)
        {
            if(lagFrames == 0)
            {
                substepTime += deltaTime;
            }else{
                substepTime += deltaTime / 3.0; // slow down sim by an extra third if lagging
            }
            
        }

        bool step = false;
        int steps = 0;
        float processedTime = 0.0f;

        while(substepTime >= dt && steps < maxSteps)
        {
            substepTime -= dt;
            processedTime += dt;
            step = true;
            steps++;
            //std::cout << "stepped!" << "\n";

            // LOGIC
            //auto start = std::chrono::high_resolution_clock::now();
            for(int substep = 0; substep < substeps; substep++)
            {
                UpdateMissile(missile, dt / substeps);

                //Update(population.bakedNetworks[0], agents[0], population.scores[0], missile, generationTime, dt / substeps, true);

                #pragma omp parallel for schedule(static)
                for(int i = 0; i < amountOfAgents; i++)
                {
                    Update(population.bakedNetworks[i], agents[i], population.scores[i], missile, generationTime, dt / substeps);
                }
            }
            //auto end = std::chrono::high_resolution_clock::now();
            //auto time = end - start;

            //std::cout << "Update: " << time << "\n";
        }

        if (framesAfterNewGen > 150)
        {
            generationTime += processedTime;
            accumulatedTime += processedTime;
        }

        if (substepTime >= dt)
        {
            float previousSpeed = simSpeed;
            simSpeed = max(simSpeed * 0.8f, 0.1f);

            if (lagFrames == 0)
            {
                std::cout << "Lag catch-up: reached maxSteps (" << maxSteps << "), backlog=" << substepTime / dt
                          << ". Lowering simSpeed from " << previousSpeed;

                if(previousSpeed < targetSimSpeed) targetSimSpeed = max(previousSpeed * 0.9, 0.1f);
                // if there is another distinct lag spike while throttled already,
                // lower target speed by a small amount
            }

            //std::cout << lagFrames << ") " << simSpeed << "\n";
            
            lagFrames++;
        }
        else
        {
            if(lagFrames != 0) std::cout << " to " << simSpeed << "\n"
                                         << "Caught up with backlog.\n"; 
            lagFrames = 0;
        }

        if (lagFrames == 0 && steps < maxSteps / 2) {
            simSpeed = min(simSpeed * 1.001f, targetSimSpeed);
        }

        //std::cout << steps << "\n";

        if (generationTime >= generationDuration || !missile.alive)
        {
            generationTime = 0;
            generation++;

            NextGeneration(population, 20, 0.05);

            std::fill(agents.begin(), agents.end(), Agent(Random() * 10 + 500, -10, 5, 15, 20, 500));

            missile = Agent(Random() * 10, -10, 5, 15, 20, 500);

            for(Agent& a : agents)
            {
                a.lastDist = dist(a.x, a.y, missile.x, missile.y);
            }

            viewedAgent = 0;
            framesAfterNewGen = 0;
            substepTime = 0;

            networkTopRight = Vec2(-1e9f);
            for (int n = 0; n < population.bakedNetworks[viewedAgent].nodes.x.size(); ++n) {
                networkTopRight.x = max(networkTopRight.x, population.bakedNetworks[viewedAgent].nodes.x[n]);
                networkTopRight.y = max(networkTopRight.y, population.bakedNetworks[viewedAgent].nodes.y[n]);
            }
        }

        deltaTime /= simSpeed;

        auto inputsStart = std::chrono::high_resolution_clock::now();

        time = inputsStart - frameStart;

        //std::cout << "All agents: " << time << "\n";

        if(inputState.IsDown(GLFW_KEY_R))
        {
            simSpeed *= exp(1.25 * deltaTime);
            targetSimSpeed = simSpeed;
        }

        if(inputState.IsDown(GLFW_KEY_F))
        {
            simSpeed *= exp(-1.25 * deltaTime);
            targetSimSpeed = simSpeed;
        }

        float targetZoomInput = 0;
        Vec2 targetPanInput = {0,0};

        smoothedDt = (smoothedDt * 4 + deltaTime) / 5;

        lastFrameTime = currentFrameTime;

        // Prevent camera jumps during frame spikes by clamping the effective input delta.
        float cameraDt = deltaTime;
        if (cameraDt < 0.0001f)
            cameraDt = 0.0001f;
        if (cameraDt > 0.1f)
            cameraDt = 0.1f;

        if(inputState.IsDown(GLFW_KEY_E))
        {
            targetZoomInput = 1.25;
        }

        if(inputState.IsDown(GLFW_KEY_Q))
        {
            targetZoomInput = -1.25;
        }

        zoomInput = (targetZoomInput * 10 + zoomInput * (1 + 1 / cameraDt)) / (11 + 1 / cameraDt);
        camera.zoom *= exp(zoomInput * cameraDt);
        camera.zoom = min(camera.zoom, 10.0f);
        camera.zoom = max(camera.zoom, 0.01f);

        if(inputState.IsDown(GLFW_KEY_W))
        {
            targetPanInput.y += 1.5f;
        }

        if(inputState.IsDown(GLFW_KEY_S))
        {
            targetPanInput.y -= 1.5f;
        }

        panInput.y = (targetPanInput.y * 10 + panInput.y * (1 + 1 / cameraDt)) / (11 + 1 / cameraDt);
        camera.position.y += panInput.y * cameraDt / camera.zoom;

        if(inputState.IsDown(GLFW_KEY_D))
        {
            targetPanInput.x += 1.5f;
        }

        if(inputState.IsDown(GLFW_KEY_A))
        {
            targetPanInput.x -= 1.5f;
        }

        panInput.x = (targetPanInput.x * 10 + panInput.x * (1 + 1 / cameraDt)) / (11 + 1 / cameraDt);
        camera.position.x += panInput.x * cameraDt / camera.zoom;

        // camera warp

        if(inputState.IsDown(GLFW_KEY_RIGHT_SHIFT))
        {
            if(inputState.IsDown(GLFW_KEY_PERIOD))
                camera.position = Vec2(missile.x, missile.y);
            if(inputState.IsDown(GLFW_KEY_SLASH))
                camera.position = Vec2(agents[viewedAgent].x, agents[viewedAgent].y);
            if(inputState.IsDown(GLFW_KEY_SEMICOLON))
                camera.position = Vec2(0,-3);
            if(inputState.IsDown(GLFW_KEY_APOSTROPHE))
                camera.position = Vec2(500,-3);
        }

        ValidateCamera(camera);

        // SET VIEW TYPE

        if(inputState.WasPressed(GLFW_KEY_1))
        {
            viewType = 1;
        }

        if(inputState.WasPressed(GLFW_KEY_2))
        {
            viewType = 2;
        }

        if(inputState.WasPressed(GLFW_KEY_3))
        {
            viewType = 3;
        }

        // change viewed agent

        if(inputState.WasPressed(GLFW_KEY_RIGHT_BRACKET))
        {
            viewedAgent = (viewedAgent + 1) % amountOfAgents;
            
            networkTopRight = Vec2(-1e9f);
            for (int n = 0; n < population.bakedNetworks[viewedAgent].nodes.x.size(); ++n) {
                networkTopRight.x = max(networkTopRight.x, population.bakedNetworks[viewedAgent].nodes.x[n]);
                networkTopRight.y = max(networkTopRight.y, population.bakedNetworks[viewedAgent].nodes.y[n]);
            }
        }

        if(inputState.WasPressed(GLFW_KEY_LEFT_BRACKET))
        {
            viewedAgent = ((viewedAgent - 1) % amountOfAgents + amountOfAgents) % amountOfAgents;
            
            networkTopRight = Vec2(-1e9f);
            for (int n = 0; n < population.bakedNetworks[viewedAgent].nodes.x.size(); ++n) {
                networkTopRight.x = max(networkTopRight.x, population.bakedNetworks[viewedAgent].nodes.x[n]);
                networkTopRight.y = max(networkTopRight.y, population.bakedNetworks[viewedAgent].nodes.y[n]);
            }
        }

        auto inputsEnd = std::chrono::high_resolution_clock::now();
        
        time = inputsEnd - inputsStart;

        //std::cout << "Inputs: " << time << "\n";

        // LGDL Draw call

        auto start = std::chrono::high_resolution_clock::now();

        renderer.BeginFrame(camera, screen);

        renderer.SetState(10,0);

        const Network& viewedNetwork = population.bakedNetworks[viewedAgent];

        const Transform networkTransform = {
            {775-networkTopRight.x*20,575-networkTopRight.y*20},
            {20,20},
            0
        };

        for(int n = 0; n < viewedNetwork.nodes.type.size(); n++)
        {
            float val = 0;

            if(viewType == 1) val = viewedNetwork.nodes.current[n];
            if(viewType == 2) val = viewedNetwork.nodes.bias[n];
            if(viewType == 3) val = viewedNetwork.nodes.current[n];

            Color col = {max(-val,0),0,max(val,0),1};;

            renderer.DrawCircle(
                50,
                {{viewedNetwork.nodes.x[n] * networkTransform.scale.x + networkTransform.position.x,viewedNetwork.nodes.y[n] * networkTransform.scale.y + networkTransform.position.y},
                {0.25f * networkTransform.scale.x,0.25f * networkTransform.scale.y},
                networkTransform.rotation},
                col
            );

            if(viewedNetwork.nodes.type[n] == NodeType::Input)
            {
                renderer.DrawCircle(
                    16,
                    {{viewedNetwork.nodes.x[n] * networkTransform.scale.x + networkTransform.position.x,viewedNetwork.nodes.y[n] * networkTransform.scale.y + networkTransform.position.y},
                    {0.1f * networkTransform.scale.x,0.1f * networkTransform.scale.y},
                    networkTransform.rotation},
                    {0.1,0.5,0.1,1}
                );
            }else{
                if(viewedNetwork.nodes.type[n] == NodeType::Output)
                {
                    renderer.DrawCircle(
                    16,
                        {{viewedNetwork.nodes.x[n] * networkTransform.scale.x + networkTransform.position.x,viewedNetwork.nodes.y[n] * networkTransform.scale.y + networkTransform.position.y},
                        {0.1f * networkTransform.scale.x,0.1f * networkTransform.scale.y},
                        networkTransform.rotation},
                        {0.9,0.9,0.9,1}
                    );
                }
            }
        }

        renderer.SetState(10,-5);

        for(int c = 0; c < viewedNetwork.connections.from.size(); c++)
        {  
            int fromID =  viewedNetwork.connections.from[c];
            int toID =  viewedNetwork.connections.to[c];

            Vec2 from = {viewedNetwork.nodes.x[fromID] * networkTransform.scale.x + networkTransform.position.x, viewedNetwork.nodes.y[fromID] * networkTransform.scale.y + networkTransform.position.y};
            Vec2 to = {viewedNetwork.nodes.x[toID] * networkTransform.scale.x + networkTransform.position.x, viewedNetwork.nodes.y[toID] * networkTransform.scale.y + networkTransform.position.y};

            Vec2 delta = to - from;
            if (delta.x == 0.0f && delta.y == 0.0f) continue;
                float dir = VDir(delta);

            Vec2 offset = {
                static_cast<float>(cos(dir + Degrees(90)) * viewedNetwork.connections.pos[c]),
                static_cast<float>(sin(dir + Degrees(90)) * viewedNetwork.connections.pos[c])
            };
            offset = offset * 0.05f;

            from += offset;
            to += offset;

            float val = 0;

            if(viewType == 1) val = static_cast<float>(viewedNetwork.connections.delay[c]) / 25;
            if(viewType == 2) val = viewedNetwork.connections.weight[c];
            if(viewType == 3) val = viewedNetwork.connections.plasticity[c];

            Color col = {0,0,0,1};

            if(viewType == 1) col = {val,0,1-val,1};
            if(viewType == 2) col = {max(-val,0),0,max(val,0),1};
            if(viewType == 3) col = {0,val,0,1};
            

            renderer.SetState(10,-5);

            renderer.DrawLine(
                {from.x,from.y},
                {to.x,to.y},
                1.5,
                col
            );

            int delay = max(viewedNetwork.connections.delay[c], 1);
            float t = mod(accumulatedTime * 5 / delay, 1);
            Vec2 pos = {(from.x * (1.0f - t)) + (to.x * t), (from.y * (1.0f - t)) + (to.y * t)};
            float t2 = mod(accumulatedTime * 5 / delay + 0.5, 1);
            Vec2 pos2 = {(from.x * (1.0f - t2)) + (to.x * t2), (from.y * (1.0f - t2)) + (to.y * t2)};

            renderer.SetState(10,-4);

            renderer.DrawCircle(
                3,
                {pos,
                {1.5,1.5},
                dir},
                {1,1,1,0.5}
            );

            renderer.DrawCircle(
                3,
                {pos2,
                {1.5,1.5},
                dir},
                {1,1,1,0.5}
            );
        }

        renderer.SetState(0,-24);

        DrawAgent(agents[viewedAgent], renderer);

        renderer.DrawCircle(
            3,
            {{agents[viewedAgent].x, agents[viewedAgent].y},
            {0.25, 0.25},
            0},
            {0,0,0,1}
        );

        renderer.DrawCircle(
            3,
            {{agents[viewedAgent].x, agents[viewedAgent].y},
            {0.25, 0.25},
            PI},
            {0,0,0,1}
        );

        renderer.DrawCircle(
            6,
            {{agents[viewedAgent].x, agents[viewedAgent].y},
            {0.1, 0.1},
            0},
            {0,1,1,1}
        );

        for(int a = 30; a < amountOfAgents; a += 10)
        {   
            Agent& agent = agents[a];
            DrawAgent(agent, renderer, 0.25f);
        }

        for(int a = 0; a < 25; a++)
        {   
            Agent& agent = agents[a];
            DrawAgent(agent, renderer);
        }

        DrawAgent(missile, renderer);

        renderer.SetState(15, 0);

        renderer.Write(std::to_string(static_cast<int>(floor(1/smoothedDt))), {0,550}, 50, font, {0,0,0,1});
        renderer.Write(std::to_string(generation) + ", " + std::to_string(static_cast<int>(generationTime)), {0,500}, 50, font, {0,0,0,1});

        int throttled = std::ceil((simSpeed / targetSimSpeed) * 100);

        renderer.Write(std::to_string(viewedAgent + 1) + "/" + std::to_string(amountOfAgents), {0,25}, 25, font, {0,0,0,1});
        if(throttled == 100)
        {
            renderer.Write(std::to_string(simSpeed), {0,0}, 25, font, {0,0,0,1});
        }else{
            renderer.Write(std::to_string(simSpeed) + " " + std::to_string(throttled) + "%", {0,0}, 25, font, {0,0,0,1});
        }
        

        renderer.SetState(0, 100);

        renderer.DrawRect({-10000,-10},{20000,-1000},{1,1,1,1});

        for(int i = 0; i <= 50; i++)
        {
            float offset = 10.0f * static_cast<float>(i);
            float value = 0.25;
            if(i % 10 == 0) value = 0.75;
            float thickness = value + 0.25f;
            renderer.DrawRect({-(thickness/2) + offset,-10.0f},{thickness,-1000},{0,0,0,value});
        }

        renderer.DrawCircle(
            16,
            {{0,-10},
            {0.25,0.25},
            0},
            {1,0,0,1}
        );

        renderer.DrawCircle(
            16,
            {{500,-10},
            {0.25,0.25},
            0},
            {0,1,0,1}
        );

        auto end = std::chrono::high_resolution_clock::now();
        time = end - start;

        //std::cout << "Draw Calls: " << time << "\n";

        start = std::chrono::high_resolution_clock::now();

        renderer.Flush();

        glfwSwapBuffers(window);

        
        end = std::chrono::high_resolution_clock::now();
        time = end - start;

        auto totalTime = end - frameStart;

        //std::cout << "Render: " << time << "\n";
        //std::cout << "Total frame time: " << totalTime << "\n";
        
        //std::cout << "FPS: " << 1 / smoothedDt << "\n";
    }

    // Cleanup
    glfwTerminate();

    return 0;
}