#include <bits/stdc++.h>
using namespace std;

// ==================== SHARED DATA & INPUT ====================
const int MAXN = 505, MAXR = 205;
const double INF = 1e18;

int n, numVehicles, capacity;
int rawId[MAXN], demand[MAXN], typeNode[MAXN], reqId[MAXN];
double x[MAXN], y[MAXN], twA[MAXN], twB[MAXN], service[MAXN];
double dist[MAXN][MAXN];

int numRequests;
vector<int> reqPickups[MAXR];
int reqDelivery[MAXR];

#include <chrono>
double nowSec()
{
    return (double)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::high_resolution_clock::now().time_since_epoch()).count() / 1000.0;
}

void readInput()
{
    if (!(cin >> numVehicles >> capacity)) return;
    int rId, d, tA, tB, s, tp, rq;
    double px, py;
    cin >> rId >> px >> py >> d >> tA >> tB >> s >> tp >> rq;
    n = 1;
    rawId[1] = rId;
    x[1] = px;
    y[1] = py;
    demand[1] = d;
    twA[1] = tA;
    twB[1] = tB;
    service[1] = s;
    typeNode[1] = -1;
    reqId[1] = 0;

    numRequests = 0;
    map<int, int> reqMap;
    while (cin >> rId >> px >> py >> d >> tA >> tB >> s >> tp >> rq)
    {
        n++;
        rawId[n] = rId;
        x[n] = px;
        y[n] = py;
        demand[n] = d;
        twA[n] = tA;
        twB[n] = tB;
        service[n] = s;
        typeNode[n] = tp;
        if (!reqMap.count(rq))
        {
            numRequests++;
            reqMap[rq] = numRequests;
            reqPickups[numRequests].clear();
            reqDelivery[numRequests] = 0;
        }
        int m = reqMap[rq];
        reqId[n] = m;
        if (tp == 0) reqPickups[m].push_back(n);
        else reqDelivery[m] = n;
    }
    for (int i = 1; i <= n; i++)
        for (int j = 1; j <= n; j++)
            dist[i][j] = hypot(x[i] - x[j], y[i] - y[j]);
}

// ==================== ROUTE EVALUATION ====================
bool evaluateRoute(const vector<int>& route, double& cost)
{
    if (route.empty())
    {
        cost = 0.0;
        return true;
    }
    double curTime = twA[1] + service[1];
    int curLoad = 0, prev = 1;
    double totalDist = 0.0;
    int seenPickups[MAXR] = {0};

    for (int u : route)
    {
        totalDist += dist[prev][u];
        curTime = max(curTime + dist[prev][u], twA[u]);
        if (curTime > twB[u]) return false;
        curTime += service[u];
        curLoad += demand[u];
        if (curLoad > capacity || curLoad < 0) return false;
        int r = reqId[u];
        if (typeNode[u] == 0) seenPickups[r]++;
        else if (typeNode[u] == 1)
            if (seenPickups[r] != (int)reqPickups[r].size()) return false;
        prev = u;
    }
    totalDist += dist[prev][1];
    if (curTime + dist[prev][1] > twB[1]) return false;
    cost = totalDist;
    return true;
}

double computeTotalCost(const vector<vector<int>>& routes)
{
    double sum = 0.0;
    for (const auto& r : routes)
    {
        double c = 0.0;
        if (!evaluateRoute(r, c)) return INF;
        sum += c;
    }
    return sum;
}

// ==================== OPERATORS (insert / repair / destroy) ====================
bool insertRequest(const vector<int>& route, int rId, vector<int>& bestRoute, double& bestAddedCost)
{
    double baseCost = 0.0;
    evaluateRoute(route, baseCost);
    bestAddedCost = INF;
    bool found = false;

    vector<int> pNodes = reqPickups[rId];
    sort(pNodes.begin(), pNodes.end(), [&](int a, int b)
    {
        return twA[a] < twA[b];
    });
    vector<int> temp = route;

    for (int p : pNodes)
    {
        size_t bestPos = 0;
        bool posFound = false;
        double minCost = INF;
        for (size_t i = 0; i <= temp.size(); i++)
        {
            vector<int> cand = temp;
            cand.insert(cand.begin() + i, p);
            double c = 0.0;
            if (evaluateRoute(cand, c) && c < minCost)
            {
                minCost = c;
                bestPos = i;
                posFound = true;
            }
        }
        if (!posFound) return false;
        temp.insert(temp.begin() + bestPos, p);
    }

    size_t startDeliveryPos = 0;
    for (size_t i = 0; i < temp.size(); i++)
        if (reqId[temp[i]] == rId && typeNode[temp[i]] == 0) startDeliveryPos = i + 1;

    for (size_t i = startDeliveryPos; i <= temp.size(); i++)
    {
        vector<int> cand = temp;
        cand.insert(cand.begin() + i, reqDelivery[rId]);
        double c = 0.0;
        if (evaluateRoute(cand, c))
        {
            double added = c - baseCost;
            if (added < bestAddedCost)
            {
                bestAddedCost = added;
                bestRoute = cand;
                found = true;
            }
        }
    }
    return found;
}

void repair(vector<vector<int>>& routes, const vector<int>& unassigned)
{
    for (int rId : unassigned)
    {
        int bestR = -1;
        double minAdded = INF;
        vector<int> bestCandidate;
        for (size_t r = 0; r < routes.size(); r++)
        {
            vector<int> cand;
            double added = INF;
            if (insertRequest(routes[r], rId, cand, added) && added < minAdded)
            {
                minAdded = added;
                bestR = (int)r;
                bestCandidate = cand;
            }
        }
        if ((int)routes.size() < numVehicles)
        {
            vector<int> cand;
            double added = INF;
            if (insertRequest({}, rId, cand, added) && added < minAdded)
            {
                minAdded = added;
                bestR = (int)routes.size();
                bestCandidate = cand;
            }
        }
        if (bestR != -1)
        {
            if (bestR == (int)routes.size()) routes.push_back(bestCandidate);
            else routes[bestR] = bestCandidate;
        }
    }
    routes.erase(remove_if(routes.begin(), routes.end(), [](const vector<int>& r)
    {
        return r.empty();
    }), routes.end());
}

void destroy(vector<vector<int>>& routes, int q, int method, vector<int>& removed, mt19937& rng)
{
    removed.clear();
    vector<int> activeReqs;
    for (const auto& r : routes)
        for (int u : r)
            if (typeNode[u] == 1) activeReqs.push_back(reqId[u]);
    sort(activeReqs.begin(), activeReqs.end());
    activeReqs.erase(unique(activeReqs.begin(), activeReqs.end()), activeReqs.end());

    if (activeReqs.empty()) return;
    q = min(q, (int)activeReqs.size());

    if (method == 0)   // Random
    {
        shuffle(activeReqs.begin(), activeReqs.end(), rng);
        for (int i = 0; i < q; i++) removed.push_back(activeReqs[i]);
    }
    else if (method == 1)   // Worst Removal
    {
        vector<pair<double,int>> sv;
        for (int rId : activeReqs)
        {
            double saving = 0;
            for (const auto& r : routes)
            {
                if (find(r.begin(), r.end(), reqDelivery[rId]) == r.end()) continue;
                double c1 = 0, c2 = 0;
                evaluateRoute(r, c1);
                vector<int> stripped;
                for (int u : r) if (reqId[u] != rId) stripped.push_back(u);
                evaluateRoute(stripped, c2);
                saving = c1 - c2;
                break;
            }
            sv.push_back({saving, rId});
        }
        sort(sv.rbegin(), sv.rend());
        for (int i = 0; i < q; i++) removed.push_back(sv[i].second);
    }
    else   // Shaw / Proximity Removal
    {
        int seed = activeReqs[rng() % activeReqs.size()];
        removed.push_back(seed);
        vector<pair<double,int>> dists;
        for (int rId : activeReqs)
        {
            if (rId == seed) continue;
            double d = dist[reqDelivery[seed]][reqDelivery[rId]];
            dists.push_back({d, rId});
        }
        sort(dists.begin(), dists.end());
        int need = q - 1;
        int take = min(need, (int)dists.size());
        uniform_real_distribution<double> rd(0.0, 1.0);
        for (int i = 0; i < take; i++)
        {
            int idx = (int)(pow(rd(rng), 2.0) * dists.size());
            idx = min(idx, (int)dists.size() - 1);
            removed.push_back(dists[idx].second);
            dists.erase(dists.begin() + idx);
        }
    }

    for (int rId : removed)
        for (auto& r : routes)
            r.erase(remove_if(r.begin(), r.end(), [&](int u)
        {
            return reqId[u] == rId;
        }), r.end());
    routes.erase(remove_if(routes.begin(), routes.end(), [](const vector<int>& r)
    {
        return r.empty();
    }), routes.end());
}

// ==================== OLD ALNS (baseline, time-limited) ====================
struct Result
{
    double cost;
    vector<vector<int>> routes;
};

void oldALNS(double timeLimit, int seed, Result& res)
{
    mt19937 rng(seed);
    vector<vector<int>> curRoutes;
    vector<int> allReq(numRequests);
    iota(allReq.begin(), allReq.end(), 1);
    repair(curRoutes, allReq);
    double curCost = computeTotalCost(curRoutes);
    Result best;
    best.cost = curCost;
    best.routes = curRoutes;

    double T = max(curCost * 0.05, 1.0);
    double alpha = 0.9995;
    uniform_real_distribution<double> rnd(0.0, 1.0);
    uniform_int_distribution<int> rqQ(1, max(2, numRequests / 3));

    double start = nowSec();
    int iter = 0;
    while (nowSec() - start < timeLimit)
    {
        iter++;
        vector<vector<int>> cand = curRoutes;
        int q = rqQ(rng);
        int method = (iter % 2 == 0) ? 0 : 1;
        vector<int> removed;
        destroy(cand, q, method, removed, rng);
        repair(cand, removed);
        double candCost = computeTotalCost(cand);
        double delta = candCost - curCost;
        if (delta < 0 || exp(-delta / max(T, 1e-4)) > rnd(rng))
        {
            curRoutes = cand;
            curCost = candCost;
            if (curCost < best.cost)
            {
                best.cost = curCost;
                best.routes = curRoutes;
            }
        }
        T *= alpha;
    }
    res = best;
}

// ==================== HGS (Hybrid Genetic Search) ====================
struct Indiv
{
    vector<int> seq;
    double cost;
    vector<vector<int>> routes;
    bool operator<(const Indiv& o) const
    {
        return cost < o.cost;
    }
};

double decodeSeq(const vector<int>& seq, vector<vector<int>>& outRoutes)
{
    outRoutes.clear();
    for (int rId : seq)
    {
        int bestR = -1;
        double bestAdd = INF;
        vector<int> bestRoute;
        for (size_t r = 0; r < outRoutes.size(); r++)
        {
            vector<int> cand;
            double add = INF;
            if (insertRequest(outRoutes[r], rId, cand, add) && add < bestAdd)
            {
                bestAdd = add;
                bestR = (int)r;
                bestRoute = cand;
            }
        }
        if ((int)outRoutes.size() < numVehicles)
        {
            vector<int> cand;
            double add = INF;
            if (insertRequest({}, rId, cand, add) && add < bestAdd)
            {
                bestAdd = add;
                bestR = (int)outRoutes.size();
                bestRoute = cand;
            }
        }
        if (bestR == -1) return INF;
        if (bestR == (int)outRoutes.size()) outRoutes.push_back(bestRoute);
        else outRoutes[bestR] = bestRoute;
    }
    return computeTotalCost(outRoutes);
}

vector<int> crossoverOX(const vector<int>& p1, const vector<int>& p2, mt19937& rng)
{
    int m = (int)p1.size();
    int a = rng() % m, b = rng() % m;
    if (a > b) swap(a, b);
    vector<int> child(m, -1);
    for (int i = a; i <= b; i++) child[i] = p1[i];
    int pos = (b + 1) % m;
    for (int i = 0; i < m; i++)
    {
        int v = p2[(b + 1 + i) % m];
        if (find(child.begin(), child.end(), v) == child.end())
        {
            while (child[pos] != -1) pos = (pos + 1) % m;
            child[pos] = v;
        }
    }
    return child;
}

vector<int> mutateSeq(vector<int> seq, mt19937& rng)
{
    int m = (int)seq.size();
    int op = rng() % 3;
    if (op == 0 && m >= 2)   // swap
    {
        int i = rng() % m, j = rng() % m;
        swap(seq[i], seq[j]);
    }
    else if (op == 1 && m >= 2)   // reverse segment
    {
        int i = rng() % m, j = rng() % m;
        if (i > j) swap(i, j);
        reverse(seq.begin() + i, seq.begin() + j + 1);
    }
    else   // shift
    {
        if (m == 0) return seq;
        int i = rng() % m, j = rng() % m;
        int v = seq[i];
        seq.erase(seq.begin() + i);
        seq.insert(seq.begin() + j, v);
    }
    return seq;
}

// ==================== ALNS + HGS (single-threaded) ====================
Result runHGSALNS(double timeLimit, int seed)
{
    mt19937 rng(seed);
    Result best;
    best.cost = INF;

    int popSize = 20;
    vector<Indiv> pop;
    vector<int> allReq(numRequests);
    iota(allReq.begin(), allReq.end(), 1);

    for (int i = 0; i < popSize; i++)
    {
        vector<int> seq = allReq;
        shuffle(seq.begin(), seq.end(), rng);
        vector<vector<int>> routes;
        double c = decodeSeq(seq, routes);
        if (c < INF) pop.push_back({seq, c, routes});
    }
    if (pop.empty())
    {
        vector<vector<int>> routes;
        repair(routes, allReq);
        double c = computeTotalCost(routes);
        if (c < INF)
        {
            vector<int> seq(allReq);
            pop.push_back({seq, c, routes});
        }
    }
    sort(pop.begin(), pop.end());
    if (!pop.empty())
    {
        best.cost = pop[0].cost;
        best.routes = pop[0].routes;
    }

    int nOp = 3;
    vector<double> score(nOp, 0.0);
    vector<int> useCnt(nOp, 0);
    double T = max(best.cost * 0.05, 1.0);
    uniform_real_distribution<double> rnd(0.0, 1.0);

    double start = nowSec();
    int iter = 0;
    while (nowSec() - start < timeLimit)
    {
        iter++;
        int idx1 = rng() % pop.size();
        vector<vector<int>> curRoutes = pop[idx1].routes;
        double curCost = pop[idx1].cost;

        int q = max(1, numRequests / 5) + (rng() % max(1, numRequests / 5));
        int method = rng() % nOp;
        vector<int> removed;
        vector<vector<int>> candRoutes = curRoutes;
        destroy(candRoutes, q, method, removed, rng);
        repair(candRoutes, removed);
        double candCost = computeTotalCost(candRoutes);

        double delta = candCost - curCost;
        bool accept = false;
        if (delta < 0 || exp(-delta / max(T, 1e-4)) > rnd(rng)) accept = true;
        if (accept)
        {
            curRoutes = candRoutes;
            curCost = candCost;
            score[method] += 1.0;
            useCnt[method]++;
            if (curCost < best.cost)
            {
                best.cost = curCost;
                best.routes = curRoutes;
            }
        }
        T *= 0.999;

        if (iter % 10 == 0 && !curRoutes.empty())
        {
            vector<int> seq;
            for (const auto& r : curRoutes)
                for (int u : r)
                    if (typeNode[u] == 1) seq.push_back(reqId[u]);
            if (!seq.empty())
            {
                vector<vector<int>> chk;
                double c = decodeSeq(seq, chk);
                if (c < INF && c < pop.back().cost)
                {
                    pop.back() = {seq, c, chk};
                    sort(pop.begin(), pop.end());
                    if (pop[0].cost < best.cost)
                    {
                        best.cost = pop[0].cost;
                        best.routes = pop[0].routes;
                    }
                }
            }
        }
    }
    return best;
}

// ==================== OUTPUT ====================
void printResult(const Result& res)
{
    cout << fixed << setprecision(2);
    cout << res.routes.size() << " " << res.cost << "\n";
    for (const auto& r : res.routes)
    {
        cout << 0 << " ";
        for (int u : r) cout << rawId[u] << " ";
        cout << 0 << "\n";
    }
}

// ==================== MAIN ====================
int main(int argc, char* argv[])
{
    ios_base::sync_with_stdio(false);
    cin.tie(nullptr);
    if (argc > 1) freopen(argv[1], "r", stdin);

    double timeLimit = 30.0;
    int mode = 0;

    for (int i = 2; i < argc; i++)
    {
        string s = argv[i];
        if (s == "-t" && i + 1 < argc) timeLimit = stod(argv[++i]);
        else if (s == "-m" && i + 1 < argc)
        {
            string md = argv[++i];
            if (md == "old") mode = 0;
            else if (md == "new") mode = 1;
            else if (md == "compare") mode = 2;
        }
    }

    readInput();

    if (mode == 0 || mode == 2)
    {
        Result r;
        r.cost = INF;
        oldALNS(timeLimit, 42, r);
        cerr << "[OLD ALNS] cost=" << r.cost << " routes=" << r.routes.size() << " time=" << timeLimit << "s\n";
        if (mode == 0) printResult(r);
    }
    if (mode == 1 || mode == 2)
    {
        Result r;
        r.cost = INF;
        r = runHGSALNS(timeLimit, 1000);
        cerr << "[ALNS+HGS] cost=" << r.cost << " routes=" << r.routes.size() << " time=" << timeLimit << "s\n";
        if (mode == 1) printResult(r);
    }
    return 0;
}
