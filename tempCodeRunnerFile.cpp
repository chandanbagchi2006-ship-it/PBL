
#include <iostream>
#include <vector>
#include <algorithm>
using namespace std;

int main() {
    int n;
    cout << "Enter number of activities: ";
    cin >> n;

    vector<pair<int, int>> a(n);

    cout << "Enter start and finish times:\n";
    for (int i = 0; i < n; i++) {
        cin >> a[i].first >> a[i].second;
    }

    sort(a.begin(), a.end(),
         [](pair<int, int> x, pair<int, int> y) {
             return x.second < y.second;
         });

    cout << "Selected activities:\n";

    int lastFinish = -1;

    for (int i = 0; i < n; i++) {
        if (a[i].first >= lastFinish) {
            cout << "(" << a[i].first << ", "
                 << a[i].second << ")\n";
            lastFinish = a[i].second;
        }
    }

    return 0;
}

