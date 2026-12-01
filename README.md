# Intelligent Warehouse Robot & Automated Order Fulfillment System

DSA project (C++). Menu-based console program that runs a small automated warehouse:
robots pick products from racks, carry them to packing stations, and go to charging docks when the battery is low.

No STL containers are used. Every list, queue, stack, tree and graph is written by hand with `new` / `delete`.

## How to run

```
g++ -std=c++11 DSA_PROJECT.cpp -o warehouse
./warehouse
```

Keep all `.txt` files in the same folder as the program. They are loaded on start.

## Data files

| File | Format |
|---|---|
| locations.txt | `ID TYPE NAME` (TYPE = RACK / PACKING / CHARGING) |
| pathways.txt | `FROM TO DISTANCE OPEN/BLOCKED` |
| racks.txt | `RACK_ID LOCATION` |
| products.txt | `ID WEIGHT_KG REORDER_LEVEL NAME` |
| stock.txt | `PRODUCT RACK QUANTITY` |
| robots.txt | `ID TYPE BATTERY LOCATION` (Picker / Carrier / HeavyDuty) |
| chargers.txt | `ID LOCATION SLOTS` |
| orders.txt | `ORDER CUSTOMER N  P1 Q1 ... Pn Qn` |

## Modules and data structures

| # | Module | Data structure / algorithm |
|---|---|---|
| 1 | Warehouse layout | Adjacency-list graph, BFS (reachability), Dijkstra (shortest route) |
| 2 | Inventory | AVL tree of products, linked list of rack stock, linked list of reservations |
| 3 | Orders | Linked list of orders and items, FIFO queue of pending orders |
| 4 | Robots | Base class `Robot` + `Picker` (15 kg), `Carrier` (30 kg), `HeavyDuty` (60 kg) |
| 5 | Assignment & picking plan | Nearest racks via Dijkstra, trips split by capacity, best robot chosen |
| 6 | Execution | Checks route, capacity, battery and reservations before changing anything |
| 7 | Charging | Nearest charger with a free slot, FIFO waiting queue per charger |
| 8 | Undo | Linked stack of stock updates, pathway changes, maintenance changes |

## Main rules

- **Dijkstra ties:** shorter distance, then fewer locations, then smaller Location ID.
- **Battery per leg:** `distance × rate × (1 + 0.5 × carriedWeight / capacity)`.
  Rates: Picker 0.20, Carrier 0.25, HeavyDuty 0.35.
- **Safety reserve:** a plan is only accepted if the robot keeps at least 10% battery.
- **Charging:** robots below 20% are not given new orders and can be sent to charge.
- **Robot choice:** fewest trips, then shortest total distance, then smallest Robot ID.
- **Stock:** `available = quantity − reserved`. An order reserves stock when it is assigned, and the stock is removed when the trip is executed. Cancelling an order releases its reserved stock.
- **Blocked pathway during execution:** the route is calculated again. If no route is left, the trip fails safely and nothing changes.
- **Low stock alert:** shown when available stock ≤ reorder level.

## Example flow

1. `5 → 2` assigns every pending order to the best robot and prints each plan.
2. `6 → 2` runs a whole order trip by trip.
3. `1 → 4` blocks a pathway, then run an order to see the route get recalculated.
4. `6 → 6` shows the charging stations and their waiting queues.
5. `7 → 2` undoes the last admin change.
