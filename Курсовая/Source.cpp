#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

struct Graph
{
    int size = 0;
    std::vector<std::vector<int>> adj;

    Graph() = default;
    explicit Graph(int n) : size(n), adj(n) {}

    void addEdge(int a, int b)
    {
        adj[a].push_back(b);
        adj[b].push_back(a);
    }

    void sortNeighbors()
    {
        for (auto& list : adj)
            std::sort(list.begin(), list.end());
    }
};

struct SearchStats
{
    int discovered = 0;
    size_t peakSize = 0;
};

struct Workspace
{
    std::vector<char> visited;
    std::vector<int> parent;
    std::vector<int> dist;
    std::vector<size_t> nextIndex;
    std::vector<int> buffer;

    explicit Workspace(int n) : visited(n), parent(n), dist(n), nextIndex(n)
    {
        buffer.reserve(n);
    }

    void reset()
    {
        std::fill(visited.begin(), visited.end(), 0);
        std::fill(parent.begin(), parent.end(), -1);
        std::fill(dist.begin(), dist.end(), -1);
        std::fill(nextIndex.begin(), nextIndex.end(), 0);
        buffer.clear();
    }
};

bool dfsSearch(const Graph& graph, int start, int target, Workspace& ws, SearchStats& stats)
{
    ws.buffer.push_back(start);
    ws.visited[start] = 1;
    stats.discovered = 1;
    stats.peakSize = 1;

    while (!ws.buffer.empty())
    {
        int current = ws.buffer.back();
        if (current == target) return true;
        if (ws.nextIndex[current] == graph.adj[current].size())
        {
            ws.buffer.pop_back();
            continue;
        }
        int neighbor = graph.adj[current][ws.nextIndex[current]++];
        if (ws.visited[neighbor]) continue;
        ws.visited[neighbor] = 1;
        ws.parent[neighbor] = current;
        ws.buffer.push_back(neighbor);
        ++stats.discovered;
        stats.peakSize = std::max(stats.peakSize, ws.buffer.size());
    }
    return false;
}

bool bfsSearch(const Graph& graph, int start, int target, Workspace& ws, SearchStats& stats)
{
    size_t head = 0;
    ws.buffer.push_back(start);
    ws.dist[start] = 0;
    stats.discovered = 1;
    stats.peakSize = 1;

    while (head < ws.buffer.size())
    {
        int current = ws.buffer[head++];
        if (current == target) return true;
        for (int neighbor : graph.adj[current])
        {
            if (ws.dist[neighbor] != -1) continue;
            ws.dist[neighbor] = ws.dist[current] + 1;
            ws.parent[neighbor] = current;
            ws.buffer.push_back(neighbor);
            ++stats.discovered;
        }
        stats.peakSize = std::max(stats.peakSize, ws.buffer.size() - head);
    }
    return false;
}

int pathLength(const std::vector<int>& parent, int start, int target)
{
    int length = 0;
    for (int v = target; v != start; v = parent[v])
        ++length;
    return length;
}

bool isValidPath(const Graph& graph, const std::vector<int>& parent, int start, int target)
{
    int steps = 0;
    for (int v = target; v != start; v = parent[v])
    {
        if (parent[v] == -1 || ++steps > graph.size)
            return false;
        const auto& list = graph.adj[parent[v]];
        if (!std::binary_search(list.begin(), list.end(), v))
            return false;
    }
    return true;
}

Graph generateRandomGraph(int n, int edgeTarget, std::mt19937& rng)
{
    Graph graph(n);
    std::vector<int> label(n);
    std::iota(label.begin(), label.end(), 0);
    std::shuffle(label.begin(), label.end(), rng);

    std::unordered_set<long long> used;
    auto tryAdd = [&](int a, int b)
        {
            if (a == b) return false;
            long long key = static_cast<long long>(std::min(a, b)) * n + std::max(a, b);
            if (!used.insert(key).second) return false;
            graph.addEdge(a, b);
            return true;
        };

    for (int i = 1; i < n; ++i)
    {
        std::uniform_int_distribution<int> parentDist(0, i - 1);
        tryAdd(label[i], label[parentDist(rng)]);
    }

    size_t edgeCount = n - 1;
    std::uniform_int_distribution<int> vertexDist(0, n - 1);
    while (edgeCount < static_cast<size_t>(edgeTarget))
    {
        int a = vertexDist(rng);
        int b = vertexDist(rng);
        if (tryAdd(a, b))
            ++edgeCount;
    }

    graph.sortNeighbors();
    return graph;
}

Graph generateGridGraph(int side, double blockedShare, std::mt19937& rng)
{
    Graph graph(side * side);
    std::vector<char> blocked(side * side);
    std::bernoulli_distribution blockDist(blockedShare);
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

std::vector<int> largestComponent(const Graph& graph)
{
    std::vector<char> seen(graph.size, 0);
    std::vector<int> best;
    std::vector<int> current;

    for (int s = 0; s < graph.size; ++s)
    {
        if (seen[s]) continue;
        current.clear();
        current.push_back(s);
        seen[s] = 1;
        for (size_t head = 0; head < current.size(); ++head)
        {
            for (int neighbor : graph.adj[current[head]])
            {
                if (!seen[neighbor])
                {
                    seen[neighbor] = 1;
                    current.push_back(neighbor);
                }
            }
        }
        if (current.size() > best.size())
            best = current;
    }
    return best;
}

template <class Func>
long long measureNs(Func&& func)
{
    auto begin = std::chrono::high_resolution_clock::now();
    func();
    auto end = std::chrono::high_resolution_clock::now();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count();
}

struct Totals
{
    double dfsTime = 0, bfsTime = 0;
    double dfsPath = 0, bfsPath = 0;
    double dfsDiscovered = 0, bfsDiscovered = 0;
    double dfsPeak = 0, bfsPeak = 0;
    int errors = 0;
};

void runTest(const Graph& graph, int start, int target, Workspace& ws, Totals& totals)
{
    bool dfsFound = false;
    bool bfsFound = false;
    SearchStats dfsStats;
    SearchStats bfsStats;

    ws.reset();
    long long dfsNs = measureNs([&]() { dfsFound = dfsSearch(graph, start, target, ws, dfsStats); });
    if (!dfsFound || !isValidPath(graph, ws.parent, start, target))
        ++totals.errors;
    totals.dfsPath += pathLength(ws.parent, start, target);

    ws.reset();
    long long bfsNs = measureNs([&]() { bfsFound = bfsSearch(graph, start, target, ws, bfsStats); });
    if (!bfsFound || !isValidPath(graph, ws.parent, start, target))
        ++totals.errors;
    totals.bfsPath += pathLength(ws.parent, start, target);

    totals.dfsTime += dfsNs;
    totals.bfsTime += bfsNs;
    totals.dfsDiscovered += dfsStats.discovered;
    totals.bfsDiscovered += bfsStats.discovered;
    totals.dfsPeak += dfsStats.peakSize;
    totals.bfsPeak += bfsStats.peakSize;
}

void printTotals(const std::string& kind, int n, int count, const Totals& t)
{
    std::cout << kind << ' ' << n << ' '
        << t.dfsTime / count / 1000.0 << ' ' << t.bfsTime / count / 1000.0 << ' '
        << t.dfsPath / count << ' ' << t.bfsPath / count << ' '
        << t.dfsDiscovered / count << ' ' << t.bfsDiscovered / count << ' '
        << t.dfsPeak / count << ' ' << t.bfsPeak / count << ' '
        << t.errors << '\n';
}

void runRandomSeries(int n, int count, std::mt19937& rng)
{
    Workspace ws(n);
    Totals totals;
    std::uniform_int_distribution<int> vertexDist(0, n - 1);

    for (int i = 0; i < count; ++i)
    {
        Graph graph = generateRandomGraph(n, 2 * n, rng);
        int start = vertexDist(rng);
        int target = vertexDist(rng);
        while (target == start)
            target = vertexDist(rng);
        runTest(graph, start, target, ws, totals);
    }
    printTotals("random", n, count, totals);
}

void runGridSeries(int side, int count, std::mt19937& rng)
{
    int n = side * side;
    Workspace ws(n);
    Totals totals;

    for (int i = 0; i < count; ++i)
    {
        Graph graph;
        std::vector<int> component;
        do
        {
            graph = generateGridGraph(side, 0.25, rng);
            component = largestComponent(graph);
        } while (component.size() < 2);

        std::uniform_int_distribution<size_t> indexDist(0, component.size() - 1);
        int start = component[indexDist(rng)];
        int target = component[indexDist(rng)];
        while (target == start)
            target = component[indexDist(rng)];
        runTest(graph, start, target, ws, totals);
    }
    printTotals("grid", n, count, totals);
}

void printExample()
{
    Graph graph(6);
    graph.addEdge(0, 1);
    graph.addEdge(0, 2);
    graph.addEdge(1, 3);
    graph.addEdge(3, 4);
    graph.addEdge(4, 5);
    graph.addEdge(2, 5);
    graph.sortNeighbors();

    Workspace ws(6);
    auto printPath = [&](const std::string& name)
        {
            std::vector<int> path;
            for (int v = 5; v != -1; v = ws.parent[v])
                path.push_back(v + 1);
            std::reverse(path.begin(), path.end());
            std::cout << name;
            for (int v : path)
                std::cout << ' ' << v;
            std::cout << '\n';
        };

    SearchStats stats;

    ws.reset();
    dfsSearch(graph, 0, 5, ws, stats);
    printPath("example-dfs");

    ws.reset();
    bfsSearch(graph, 0, 5, ws, stats);
    printPath("example-bfs");
}

int main()
{
    const int graphsPerSize = 1000;
    std::mt19937 rng(20261203);
    std::cout << std::fixed << std::setprecision(3);

    printExample();

    const std::vector<int> randomSizes = { 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000 };
    for (int n : randomSizes)
        runRandomSeries(n, graphsPerSize, rng);

    const std::vector<int> gridSides = { 4, 5, 7, 10, 14, 22, 32, 45, 71, 100 };
    for (int side : gridSides)
        runGridSeries(side, graphsPerSize, rng);

    return 0;
}
