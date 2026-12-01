#include <bits/stdc++.h>
#define lli long long
#define downl '\n'

using namespace std;

const int maxN = 505;
const int maxR = 205;
const double inf = 1e18;

int n;
int numVehicles, capacity;
// Lưu thông tin từng điểm (node 1 là kho Depot)
int rawId[maxN], demand[maxN], typeNode[maxN], reqId[maxN];
double x[maxN], y[maxN], twA[maxN], twB[maxN], service[maxN];
double dist[maxN][maxN];

int numRequests;
vector<int> reqPickups[maxR]; // Danh sách các điểm lấy hàng (Pickup) của request r
int reqDelivery[maxR];        // Điểm giao hàng (Delivery) duy nhất của request r

// Kiểm tra tính hợp lệ của 1 tuyến và tính tổng quãng đường (cost)
bool evaluateRoute(const vector<int>& route, double& cost)
{
    if (route.empty())
    {
        cost = 0.0;
        return true;
    }
    double curTime = twA[1] + service[1]; // Thời điểm xe rời kho
    int curLoad = 0;
    int prev = 1;
    double totalDist = 0.0;
    int seenPickups[maxR]; // Đếm số điểm pickup đã ghé của từng request
    memset(seenPickups, 0, sizeof(seenPickups));

    for (int u : route)
    {
        totalDist += dist[prev][u];
        curTime = max(curTime + dist[prev][u], twA[u]); // Đến sớm thì đợi đến twA[u]
        if (curTime > twB[u]) // Vi phạm cửa sổ thời gian
        {
            return false;
        }
        curTime += service[u];
        curLoad += demand[u];
        if (curLoad > capacity || curLoad < 0) // Vi phạm tải trọng xe
        {
            return false;
        }
        int r = reqId[u];
        if (typeNode[u] == 0) // Điểm Pickup
        {
            seenPickups[r]++;
        }
        else if (typeNode[u] == 1) // Điểm Delivery: chỉ hợp lệ nếu đã ghé đủ các Pickup của request r
        {
            if (seenPickups[r] != (int)reqPickups[r].size())
            {
                return false;
            }
        }
        prev = u;
    }
    // Quay về kho trung tâm
    totalDist += dist[prev][1];
    double returnTime = curTime + dist[prev][1];
    if (returnTime > twB[1]) // Trễ giờ đóng cửa của kho
    {
        return false;
    }
    cost = totalDist;
    return true;
}

// Tính tổng chi phí toàn bộ đội xe (trả về inf nếu có tuyến không hợp lệ)
double computeTotalCost(const vector<vector<int>>& routes)
{
    double sum = 0.0;
    for (const auto& r : routes)
    {
        double c = 0.0;
        if (evaluateRoute(r, c))
        {
            sum += c;
        }
        else
        {
            return inf;
        }
    }
    return sum;
}

// Chèn tham lam toàn bộ node của request rId vào 1 tuyến sao cho chi phí tăng thêm ít nhất
bool insertRequest(const vector<int>& route, int rId, vector<int>& bestRoute, double& bestAddedCost)
{
    double baseCost = 0.0;
    evaluateRoute(route, baseCost);
    bestAddedCost = inf;
    bool found = false;

    // 1. Sắp xếp các điểm Pickup theo thời gian mở cửa sổ twA tăng dần rồi chèn lần lượt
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
        double minCost = inf;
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
        if (!posFound)
        {
            return false;
        }
        temp.insert(temp.begin() + bestPos, p);
    }

    // 2. Tìm vị trí của điểm Pickup cuối cùng của rId để ép Delivery nằm sau nó
    size_t startDeliveryPos = 0;
    for (size_t i = 0; i < temp.size(); i++)
    {
        if (reqId[temp[i]] == rId && typeNode[temp[i]] == 0)
        {
            startDeliveryPos = i + 1;
        }
    }

    // 3. Thử chèn điểm Delivery vào mọi vị trí hợp lệ phía sau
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

// Toán tử Repair: Chèn lại danh sách request chưa phân công vào các tuyến hiện có hoặc mở xe mới
void repair(vector<vector<int>>& routes, const vector<int>& unassigned)
{
    for (int rId : unassigned)
    {
        int bestR = -1;
        double minAdded = inf;
        vector<int> bestCandidateRoute;

        // Thử chèn vào từng tuyến đang chạy
        for (size_t r = 0; r < routes.size(); r++)
        {
            vector<int> cand;
            double added = inf;
            if (insertRequest(routes[r], rId, cand, added))
            {
                if (added < minAdded)
                {
                    minAdded = added;
                    bestR = r;
                    bestCandidateRoute = cand;
                }
            }
        }

        // Thử mở thêm tuyến xe mới nếu chưa vượt quá số xe tối đa
        if ((int)routes.size() < numVehicles)
        {
            vector<int> cand;
            double added = inf;
            if (insertRequest({}, rId, cand, added))
            {
                if (added < minAdded)
                {
                    minAdded = added;
                    bestR = (int)routes.size();
                    bestCandidateRoute = cand;
                }
            }
        }

        if (bestR != -1)
        {
            if (bestR == (int)routes.size())
            {
                routes.push_back(bestCandidateRoute);
            }
            else
            {
                routes[bestR] = bestCandidateRoute;
            }
        }
    }

    routes.erase(remove_if(routes.begin(), routes.end(), [](const vector<int>& r)
    {
        return r.empty();
    }), routes.end());
}

// Toán tử Destroy: Gỡ bỏ q request ra khỏi các tuyến (method 0: Random, method 1: Worst Removal)
void destroy(vector<vector<int>>& routes, int q, int method, vector<int>& removed, mt19937& rng)
{
    removed.clear();
    vector<int> activeReqs;
    for (const auto& r : routes)
    {
        for (int u : r)
        {
            if (typeNode[u] == 1) // Lấy danh sách request đang hoạt động qua node Delivery
            {
                activeReqs.push_back(reqId[u]);
            }
        }
    }

    if (activeReqs.empty())
    {
        return;
    }
    q = min(q, (int)activeReqs.size());

    if (method == 0) // Random Removal: Chọn ngẫu nhiên q request
    {
        shuffle(activeReqs.begin(), activeReqs.end(), rng);
        for (int i = 0; i < q; i++)
        {
            removed.push_back(activeReqs[i]);
        }
    }
    else // Worst Removal: Chọn q request giúp tiết kiệm chi phí nhiều nhất khi rút ra
    {
        vector<pair<double, int>> costSavings;
        for (int rId : activeReqs)
        {
            double saving = 0.0;
            for (const auto& r : routes)
            {
                auto it = find_if(r.begin(), r.end(), [&](int u)
                {
                    return reqId[u] == rId;
                });
                if (it != r.end())
                {
                    double c1 = 0.0, c2 = 0.0;
                    evaluateRoute(r, c1);
                    vector<int> stripped;
                    for (int u : r)
                    {
                        if (reqId[u] != rId)
                        {
                            stripped.push_back(u);
                        }
                    }
                    evaluateRoute(stripped, c2);
                    saving = c1 - c2; // Độ giảm chi phí khi loại bỏ rId
                    break;
                }
            }
            costSavings.push_back({ saving, rId });
        }
        sort(costSavings.rbegin(), costSavings.rend());
        for (int i = 0; i < q; i++)
        {
            removed.push_back(costSavings[i].second);
        }
    }

    // Xóa toàn bộ node (Pickup + Delivery) của các request bị chọn khỏi lộ trình
    for (int rId : removed)
    {
        for (auto& r : routes)
        {
            r.erase(remove_if(r.begin(), r.end(), [&](int u)
            {
                return reqId[u] == rId;
            }), r.end());
        }
    }

    routes.erase(remove_if(routes.begin(), routes.end(), [](const vector<int>& r)
    {
        return r.empty();
    }), routes.end());
}

// Đọc dữ liệu đầu vào và tính ma trận khoảng cách Euclid
void read()
{
    if (!(cin >> numVehicles >> capacity))
    {
        return;
    }
    int rId, d, tA, tB, s, tp, rq;
    double px, py;
    // Đọc thông tin kho trung tâm (Depot - index 1)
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
    map<int, int> reqMap; // Ánh xạ mã request gốc sang chỉ số liên tục 1..numRequests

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

        if (reqMap.find(rq) == reqMap.end())
        {
            numRequests++;
            reqMap[rq] = numRequests;
            reqPickups[numRequests].clear();
            reqDelivery[numRequests] = 0;
        }
        int mappedReq = reqMap[rq];
        reqId[n] = mappedReq;
        if (tp == 0)
        {
            reqPickups[mappedReq].push_back(n);
        }
        else
        {
            reqDelivery[mappedReq] = n;
        }
    }

    for (int i = 1; i <= n; i++)
    {
        for (int j = 1; j <= n; j++)
        {
            dist[i][j] = hypot(x[i] - x[j], y[i] - y[j]);
        }
    }
}

// Vòng lặp tối ưu chính: LNS kết hợp tiêu chuẩn chấp nhận Simulated Annealing
void solve()
{
    mt19937 rng(42);
    vector<vector<int>> currentRoutes;
    vector<int> allReqs(numRequests);
    iota(allReqs.begin(), allReqs.end(), 1); // Tạo danh sách [1, 2, ..., numRequests]

    // Khởi tạo nghiệm ban đầu bằng cách chèn toàn bộ request vào tập tuyến rỗng
    repair(currentRoutes, allReqs);
    double currentCost = computeTotalCost(currentRoutes);

    vector<vector<int>> bestRoutes = currentRoutes;
    double bestCost = currentCost;

    double T = currentCost * 0.05; // Nhiệt độ ban đầu SA
    double alpha = 0.995;          // Hệ số làm nguội

    uniform_real_distribution<double> randReal(0.0, 1.0);
    uniform_int_distribution<int> randQ(1, max(2, numRequests / 3));

    int maxIterations = 2000;
    for (int iter = 0; iter < maxIterations; iter++)
    {
        vector<vector<int>> candRoutes = currentRoutes;
        int q = randQ(rng);
        int method = (iter % 2 == 0) ? 0 : 1; // Đổi luân phiên 2 toán tử phá hủy

        vector<int> removed;
        destroy(candRoutes, q, method, removed, rng);
        repair(candRoutes, removed);

        double candCost = computeTotalCost(candRoutes);
        double delta = candCost - currentCost;

        // Chấp nhận nghiệm tốt hơn, hoặc nghiệm xấu hơn theo xác suất Metropolis
        if (delta < 0 || exp(-delta / max(T, 1e-4)) > randReal(rng))
        {
            currentRoutes = candRoutes;
            currentCost = candCost;
            if (currentCost < bestCost)
            {
                bestCost = currentCost;
                bestRoutes = currentRoutes;
            }
        }
        T *= alpha;
    }

    // In kết quả tối ưu tìm được
    cout << fixed << setprecision(2);
    cout << bestRoutes.size() << " " << bestCost << downl;
    for (size_t i = 0; i < bestRoutes.size(); i++)
    {
        cout << 0 << " ";
        for (int u : bestRoutes[i])
        {
            cout << rawId[u] << " ";
        }
        cout << 0 << downl;
    }
}

int main(int argc, char* argv[])
{
    ios_base::sync_with_stdio(false);
    cin.tie(nullptr);
    if (argc > 1)
    {
        freopen(argv[1], "r", stdin);
    }
    read();
    solve();
    return 0;
}