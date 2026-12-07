#include <algorithm>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <print>
#include <queue>
#include <random>
#include <stack>
#include <string>
#include <unordered_set>
#include <vector>

using namespace std;

struct Graph {
    int size = 0;
    vector<vector<int>> adj;

    Graph() = default;
    explicit Graph(int n) : size(n), adj(n) {}

    void addEdge(int a, int b)
    {
        adj[a].push_back(b);
        adj[b].push_back(a);
    }

    void sortNeighbors()
    {
        for (auto& vec : adj)
            sort(vec.begin(), vec.end());
    }
};

struct SearchStats {
    int discovered = 0;
    int peakSize = 0;
};

bool dfsSearch(const Graph& graph, int start, int target,
    vector<char>& visited, vector<int>& parent,
    SearchStats& stats)
{
    stack<int> st;
    st.push(start);
    visited[start] = 1;
    parent[start] = -1;
    stats = { 1, 1 };

    while (!st.empty())
    {
        int v = st.top();
        st.pop();

        if (v == target) return true;

        for (int u : graph.adj[v])
        {
            if (visited[u]) continue;
            visited[u] = 1;
            parent[u] = v;
            st.push(u);
            ++stats.discovered;
        }
        stats.peakSize = max(stats.peakSize, (int)st.size());
    }
    return false;
}

bool bfsSearch(const Graph& graph, int start, int target,
    vector<char>& visited, vector<int>& parent,
    SearchStats& stats)
{
    queue<int> q;
    q.push(start);
    visited[start] = 1;
    parent[start] = -1;
    stats = { 1, 1 };

    while (!q.empty())
    {
        int v = q.front();
        q.pop();

        if (v == target) return true;

        for (int u : graph.adj[v])
        {
            if (visited[u]) continue;
            visited[u] = 1;
            parent[u] = v;
            q.push(u);
            ++stats.discovered;
        }
        stats.peakSize = max(stats.peakSize, (int)q.size());
    }
    return false;
}

int pathLength(const vector<int>& parent, int start, int target)
{
    int length = 0;
    for (int v = target; v != start; v = parent[v])
        ++length;
    return length;
}

bool isValidPath(const Graph& graph, const vector<int>& parent,
    int start, int target)
{
    int steps = 0;
    for (int v = target; v != start; v = parent[v])
    {
        if (parent[v] == -1 || ++steps > graph.size) return false;
        const auto& list = graph.adj[parent[v]];
        if (!binary_search(list.begin(), list.end(), v)) return false;
    }
    return true;
}

Graph generateRandomGraph(int n, int edgeTarget, mt19937& rng)
{
    Graph graph(n);
    vector<int> label(n);
    iota(label.begin(), label.end(), 0);
    shuffle(label.begin(), label.end(), rng);

    unordered_set<int64_t> used;
    auto tryAdd = [&](int a, int b)
        {
            if (a == b) return false;
            int64_t key = 1LL * min(a, b) * n + max(a, b);
            if (!used.insert(key).second) return false;
            graph.addEdge(a, b);
            return true;
        };

    for (int i = 1; i < n; ++i)
    {
        uniform_int_distribution<int> parentDist(0, i - 1);
        tryAdd(label[i], label[parentDist(rng)]);
    }

    int edgeCount = n - 1;
    uniform_int_distribution<int> vertexDist(0, n - 1);
    while (edgeCount < edgeTarget)
    {
        int a = vertexDist(rng);
        int b = vertexDist(rng);
        if (tryAdd(a, b)) ++edgeCount;
    }

    graph.sortNeighbors();
    return graph;
}

Graph generateGridGraph(int side, double blockedShare, mt19937& rng)
{
    Graph graph(side * side);
    vector<char> blocked(side * side);
    bernoulli_distribution blockDist(blockedShare);
    for (auto& cell : blocked)
        cell = blockDist(rng);

    for (int row = 0; row < side; ++row)
    {
        for (int col = 0; col < side; ++col)
        {
            int id = row * side + col;
            if (blocked[id]) continue;
            if (col + 1 < side && !blocked[id + 1])
                graph.addEdge(id, id + 1);
            if (row + 1 < side && !blocked[id + side])
                graph.addEdge(id, id + side);
        }
    }

    graph.sortNeighbors();
    return graph;
}

vector<int> largestComponent(const Graph& graph)
{
    vector<char> seen(graph.size, 0);
    vector<int> best, current;

    for (int s = 0; s < graph.size; ++s)
    {
        if (seen[s]) continue;
        current.clear();
        current.push_back(s);
        seen[s] = 1;
        for (int head = 0; head < (int)current.size(); ++head)
        {
            for (int u : graph.adj[current[head]])
            {
                if (!seen[u])
                {
                    seen[u] = 1;
                    current.push_back(u);
                }
            }
        }
        if (current.size() > best.size())
            best = current;
    }
    return best;
}

template <class Func>
int64_t measureNs(Func&& func)
{
    auto begin = chrono::high_resolution_clock::now();
    func();
    auto end = chrono::high_resolution_clock::now();
    return chrono::duration_cast<chrono::nanoseconds>(end - begin).count();
}

struct Totals {
    double dfsTime = 0, bfsTime = 0;
    double dfsPath = 0, bfsPath = 0;
    double dfsDiscovered = 0, bfsDiscovered = 0;
    double dfsPeak = 0, bfsPeak = 0;
    int errors = 0;
};

void runTest(const Graph& graph, int start, int target, Totals& totals)
{
    vector<char> visited(graph.size);
    vector<int> parent(graph.size);

    auto resetBuffers = [&]()
        {
            fill(visited.begin(), visited.end(), 0);
            fill(parent.begin(), parent.end(), -1);
        };

    bool dfsFound = false, bfsFound = false;
    SearchStats dfsStats, bfsStats;
    int64_t dfsNs = 0, bfsNs = 0;

    resetBuffers();
    dfsNs = measureNs([&]() {
        dfsFound = dfsSearch(graph, start, target, visited, parent, dfsStats);
        });
    if (!dfsFound || !isValidPath(graph, parent, start, target)) ++totals.errors;
    totals.dfsPath += pathLength(parent, start, target);

    resetBuffers();
    bfsNs = measureNs([&]() {
        bfsFound = bfsSearch(graph, start, target, visited, parent, bfsStats);
        });
    if (!bfsFound || !isValidPath(graph, parent, start, target)) ++totals.errors;
    totals.bfsPath += pathLength(parent, start, target);

    totals.dfsTime += dfsNs;
    totals.bfsTime += bfsNs;
    totals.dfsDiscovered += dfsStats.discovered;
    totals.bfsDiscovered += bfsStats.discovered;
    totals.dfsPeak += dfsStats.peakSize;
    totals.bfsPeak += bfsStats.peakSize;
}

void printTotals(const string& kind, int n, int count, const Totals& t)
{
    println("{} {} {:.3f} {:.3f} {:.3f} {:.3f} {:.3f} {:.3f} {:.3f} {:.3f} {}",
        kind, n,
        t.dfsTime / count / 1000.0, t.bfsTime / count / 1000.0,
        t.dfsPath / count, t.bfsPath / count,
        t.dfsDiscovered / count, t.bfsDiscovered / count,
        t.dfsPeak / count, t.bfsPeak / count,
        t.errors);
}

void runRandomSeries(int n, int count, mt19937& rng)
{
    Totals totals;
    uniform_int_distribution<int> vertexDist(0, n - 1);
    for (int i = 0; i < count; ++i)
    {
        Graph graph = generateRandomGraph(n, 2 * n, rng);
        int start = vertexDist(rng);
        int target = vertexDist(rng);
        while (target == start) target = vertexDist(rng);
        runTest(graph, start, target, totals);
    }
    printTotals("random", n, count, totals);
}

void runGridSeries(int side, int count, mt19937& rng)
{
    int n = side * side;
    Totals totals;
    for (int i = 0; i < count; ++i)
    {
        Graph graph;
        vector<int> component;
        do
        {
            graph = generateGridGraph(side, 0.25, rng);
            component = largestComponent(graph);
        } while (component.size() < 2);

        uniform_int_distribution<int> indexDist(0, (int)component.size() - 1);
        int start = component[indexDist(rng)];
        int target = component[indexDist(rng)];
        while (target == start) target = component[indexDist(rng)];
        runTest(graph, start, target, totals);
    }
    printTotals("grid", n, count, totals);
}

int main()
{
    const int graphsPerSize = 1000;
    mt19937 rng(0);

    const vector<int> randomSizes = { 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000 };
    for (int n : randomSizes)
        runRandomSeries(n, graphsPerSize, rng);

    const vector<int> gridSides = { 4, 5, 7, 10, 14, 22, 32, 45, 71, 100 };
    for (int side : gridSides)
        runGridSeries(side, graphsPerSize, rng);
}
