#include <chrono>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <vector>

using namespace std;
using namespace chrono;

const int INF = 1e9;


int generateRandomWeight() {
  return rand() % 100 + 1;
}

void floydWarshall(vector<vector<int>>& graph, int V) {
  for (int k = 0; k < V; ++k) {
    for (int i = 0; i < V; ++i) {
      for (int j = 0; j < V; ++j) {
        if (graph[i][k] != INF && graph[k][j] != INF && graph[i][k] + graph[k][j] < graph[i][j]) {
          graph[i][j] = graph[i][k] + graph[k][j];
        }
      }
    }
  }
}

int main() {
  const int V = 1000;


  vector<vector<int>> graph(V, vector<int>(V, INF));


  for (int i = 0; i < V; ++i) {
    graph[i][i] = 0;
  }


  srand(time(0));

  for (int i = 0; i < V * 2; ++i) {
    int src = rand() % V;
    int dest = rand() % V;
    int weight = generateRandomWeight();


    graph[src][dest] = weight;
  }


  auto start_time = high_resolution_clock::now();


  floydWarshall(graph, V);

  auto end_time = high_resolution_clock::now();
  auto duration = duration_cast<milliseconds>(end_time - start_time);

  cout << "Floyd-Warshall Algorithm took " << duration.count() << " milliseconds." << endl;

  return 0;
}
