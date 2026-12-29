# Where to look up parts

Use what the session has, in this order; if a host is refused, go on to the next and do not try its other pages.
Every number needs its date and source. A price in a search result's excerpt has no date: use it to compare
candidates, call it unverified, and leave `price`, `stock` and `checked` out of the parts file. If nothing can be
reached, choose by data and ask the user to look up the last few.

1. **A connected distributor tool or API** (Digi-Key, Mouser, Nexar/Octopart, Farnell) if the session has
   one. Keys belong in the environment, never in the project or the chat.
2. **JLCPCB / LCSC stock without a key:** the community index jlcsearch, documented at
   https://docs.tscircuit.com/web-apis/jlcsearch-api. Full text:
   `https://jlcsearch.tscircuit.com/api/search?q=TPS62130&limit=5` (`&package=`, `&full=true` for every
   field). Its category pages have a json button that shows the matching request. It lists stock and price
   but lags the shop: check the few parts that matter, and whether they are basic or preferred, on the
   product page.
3. **Web search** for `MPN lcsc`, `MPN digikey`, `MPN datasheet pdf`. Shop pages often refuse automated
   reading; the search result's excerpt then has to do, marked as such.
4. **The user:** a list of MPNs to paste into their distributor's BOM tool takes them a minute and gives
   exact prices. Offer it before an order.

## Reading the results

- **Price breaks:** compare at the planned quantity, reel or cut tape. Count the minimum order.
- **Stock:** three times the need covers scrap and the next batch. Under that, choose the alternative now.
- **Status:** avoid NRND, last time buy, obsolete. A part introduced 15 years ago and still cheap is fine.
- **Fakes:** buy controllers, power chips and memory from authorised distributors. A price far under
  the others on a marketplace is a warning.
- **JLCPCB classes:** basic and preferred parts are loaded already; each extended line costs a loading
  fee (a few dollars, see `pcb-manufacturing`). On a run of 5 boards ten extended lines may cost more than
  all parts together.

## Comparison table for the user

| | Option A (recommended) | Option B |
|---|---|---|
| MPN | | |
| Why | one line | one line |
| Against | one line | one line |
| Price at N, stock, date | | |
| Whole function (chip + passives, area) | | |
