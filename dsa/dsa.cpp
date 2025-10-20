#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <queue>
#include <chrono>
#include <memory>

struct Location {
    double x;
    double y;
    
    Location(double x = 0.0, double y = 0.0) : x(x), y(y) {}
};

class Rider {
public:
    int id;
    Location location;
    double created_at;
    
    Rider(int id, const Location& loc, double created_at = 0.0) 
        : id(id), location(loc), created_at(created_at) {}
};

class Driver {
public:
    int id;
    Location location;
    int capacity;
    bool available;
    
    Driver(int id, const Location& loc, int capacity = 4, bool available = true)
        : id(id), location(loc), capacity(capacity), available(available) {}
};
class GraphUtils {
public:
    static double calculateDistance(const Location& loc1, const Location& loc2) {
        return std::sqrt(std::pow(loc1.x - loc2.x, 2) + std::pow(loc1.y - loc2.y, 2));
    }
    
    static double calculateTravelTime(const Location& loc1, const Location& loc2, double speed_kmh = 30.0) {
        double distance_km = calculateDistance(loc1, loc2);
        return (distance_km / speed_kmh) * 60.0; // Convert to minutes
    }
};

class BipartiteGraph {
private:
    std::vector<std::vector<double>> cost_matrix;
    int n_riders;
    int n_drivers;

public:
    BipartiteGraph(const std::vector<Rider>& riders, const std::vector<Driver>& drivers) {
        n_riders = riders.size();
        n_drivers = drivers.size();
        
        cost_matrix.resize(n_riders, std::vector<double>(n_drivers, 0.0));
        
        for (int i = 0; i < n_riders; ++i) {
            for (int j = 0; j < n_drivers; ++j) {
                if (drivers[j].available) {
                    cost_matrix[i][j] = GraphUtils::calculateTravelTime(
                        riders[i].location, drivers[j].location);
                } else {
                    cost_matrix[i][j] = std::numeric_limits<double>::max();
                }
            }
        }
    }
    
    const std::vector<std::vector<double>>& getCostMatrix() const {
        return cost_matrix;
    }
    
    int getNumRiders() const { return n_riders; }
    int getNumDrivers() const { return n_drivers; }
};
class HungarianAlgorithm {
public:
    struct MatchResult {
        std::vector<int> assignments;
        double total_cost;
    };
    
    static MatchResult solve(const std::vector<std::vector<double>>& cost_matrix) {
        int n = cost_matrix.size();
        int m = cost_matrix[0].size();
        
        std::vector<double> u(n + 1, 0.0);
        std::vector<double> v(m + 1, 0.0);
        std::vector<int> p(m + 1, 0);
        std::vector<int> way(m + 1, 0);
        
        for (int i = 1; i <= n; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(m + 1, std::numeric_limits<double>::max());
            std::vector<bool> used(m + 1, false);
            
            do {
                used[j0] = true;
                int i0 = p[j0];
                double delta = std::numeric_limits<double>::max();
                int j1 = 0;
                
                for (int j = 1; j <= m; ++j) {
                    if (!used[j]) {
                        double cur = cost_matrix[i0 - 1][j - 1] - u[i0] - v[j];
                        if (cur < minv[j]) {
                            minv[j] = cur;
                            way[j] = j0;
                        }
                        if (minv[j] < delta) {
                            delta = minv[j];
                            j1 = j;
                        }
                    }
                }
                
                for (int j = 0; j <= m; ++j) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                
                j0 = j1;
            } while (p[j0] != 0);
            
            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }
        
        std::vector<int> assignments(n, -1);
        for (int j = 1; j <= m; ++j) {
            if (p[j] != 0) {
                assignments[p[j] - 1] = j - 1;
            }
        }
        
        double total_cost = -v[0];
        return {assignments, total_cost};
    }
};
class RideMatchingSystem {
private:
    std::vector<Rider> riders;
    std::vector<Driver> drivers;
    int rider_id_counter;
    int driver_id_counter;

public:
    RideMatchingSystem() : rider_id_counter(0), driver_id_counter(0) {}
    
    int addRider(const Location& location) {
        int id = rider_id_counter++;
        riders.emplace_back(id, location, 
                           std::chrono::duration_cast<std::chrono::seconds>(
                               std::chrono::system_clock::now().time_since_epoch()).count());
        return id;
    }
    
    int addDriver(const Location& location, int capacity = 4) {
        int id = driver_id_counter++;
        drivers.emplace_back(id, location, capacity, true);
        return id;
    }
    
    struct Match {
        int rider_id;
        int driver_id;
        double wait_time;
    };
    
    std::vector<Match> findOptimalMatches() {
        std::vector<Driver> available_drivers;
        for (const auto& driver : drivers) {
            if (driver.available) {
                available_drivers.push_back(driver);
            }
        }
        
        if (available_drivers.empty() || riders.empty()) {
            return {};
        }
        
        // Create bipartite graph and cost matrix
        BipartiteGraph graph(riders, available_drivers);
        auto cost_matrix = graph.getCostMatrix();
        
        // Apply Hungarian algorithm
        auto result = HungarianAlgorithm::solve(cost_matrix);
        
        // Format results
        std::vector<Match> matches;
        for (int i = 0; i < result.assignments.size(); ++i) {
            int driver_idx = result.assignments[i];
            if (driver_idx != -1 && i < riders.size() && driver_idx < available_drivers.size()) {
                matches.push_back({
                    riders[i].id,
                    available_drivers[driver_idx].id,
                    cost_matrix[i][driver_idx]
                });
            }
        }
        
        return matches;
    }
    
    // Greedy matching for faster real-time operation
    std::vector<Match> greedyMatching() {
        std::vector<Driver> available_drivers;
        for (const auto& driver : drivers) {
            if (driver.available) {
                available_drivers.push_back(driver);
            }
        }
        
        // Sort riders by creation time (FIFO)
        std::vector<Rider> sorted_riders = riders;
        std::sort(sorted_riders.begin(), sorted_riders.end(), 
                 [](const Rider& a, const Rider& b) { return a.created_at < b.created_at; });
        
        std::vector<Match> matches;
        
        for (const auto& rider : sorted_riders) {
            if (available_drivers.empty()) break;
            
            // Find closest available driver
            int best_driver_idx = -1;
            double min_time = std::numeric_limits<double>::max();
            
            for (int j = 0; j < available_drivers.size(); ++j) {
                double travel_time = GraphUtils::calculateTravelTime(
                    rider.location, available_drivers[j].location);
                
                if (travel_time < min_time) {
                    min_time = travel_time;
                    best_driver_idx = j;
                }
            }
            
            if (best_driver_idx != -1) {
                matches.push_back({
                    rider.id,
                    available_drivers[best_driver_idx].id,
                    min_time
                });
                available_drivers.erase(available_drivers.begin() + best_driver_idx);
            }
        }
        
        return matches;
    }
    
    // Utility functions
    void setDriverAvailability(int driver_id, bool available) {
        for (auto& driver : drivers) {
            if (driver.id == driver_id) {
                driver.available = available;
                break;
            }
        }
    }
    
    size_t getNumRiders() const { return riders.size(); }
    size_t getNumDrivers() const { return drivers.size(); }
    size_t getNumAvailableDrivers() const {
        return std::count_if(drivers.begin(), drivers.end(), 
                            [](const Driver& d) { return d.available; });
    }
};
int main() {
    RideMatchingSystem system;
    
    // Add riders at different locations
    system.addRider(Location(0.0, 0.0));  // Rider 0
    system.addRider(Location(1.0, 2.0));  // Rider 1  
    system.addRider(Location(3.0, 1.0));  // Rider 2
    system.addRider(Location(2.0, 3.0));  // Rider 3
    
    // Add drivers at different locations
    system.addDriver(Location(1.0, 1.0)); // Driver 0
    system.addDriver(Location(2.0, 0.0)); // Driver 1
    system.addDriver(Location(0.0, 3.0)); // Driver 2
    system.addDriver(Location(3.0, 2.0)); // Driver 3
    
    std::cout << "Ride-Sharing Matching System\n";
    std::cout << "Riders: " << system.getNumRiders() << "\n";
    std::cout << "Drivers: " << system.getNumDrivers() << "\n";
    std::cout << "Available Drivers: " << system.getNumAvailableDrivers() << "\n\n";
    
    // Test optimal matching (Hungarian algorithm)
    std::cout << "=== Optimal Matching (Hungarian Algorithm) ===\n";
    auto optimal_matches = system.findOptimalMatches();
    
    for (const auto& match : optimal_matches) {
        std::cout << "Rider " << match.rider_id << " -> Driver " << match.driver_id 
                  << " (Wait: " << match.wait_time << " minutes)\n";
    }
    
    // Test greedy matching
    std::cout << "\n=== Greedy Matching ===\n";
    auto greedy_matches = system.greedyMatching();
    
    for (const auto& match : greedy_matches) {
        std::cout << "Rider " << match.rider_id << " -> Driver " << match.driver_id 
                  << " (Wait: " << match.wait_time << " minutes)\n";
    }
    
    // Test with some drivers unavailable
    std::cout << "\n=== With Some Drivers Unavailable ===\n";
    system.setDriverAvailability(0, false); // Make driver 0 unavailable
    system.setDriverAvailability(2, false); // Make driver 2 unavailable
    
    auto limited_matches = system.findOptimalMatches();
    for (const auto& match : limited_matches) {
        std::cout << "Rider " << match.rider_id << " -> Driver " << match.driver_id 
                  << " (Wait: " << match.wait_time << " minutes)\n";
    }
    
    return 0;
}