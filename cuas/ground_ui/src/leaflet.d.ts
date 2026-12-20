interface LeafletLayer {
  addTo(map: LeafletMap | LeafletLayer): LeafletLayer;
  remove(): void;
  setLatLng?(ll: [number, number]): LeafletLayer;
  setRadius?(r: number): LeafletLayer;
  setLatLngs?(ll: [number, number][]): LeafletLayer;
  getLatLng?(): { lat: number; lng: number };
  on(ev: string, fn: (e: { latlng: { lat: number; lng: number } }) => void): LeafletLayer;
}

interface LeafletMap {
  setView(ll: [number, number], z: number): LeafletMap;
  addLayer(layer: LeafletLayer): LeafletMap;
  removeLayer(layer: LeafletLayer): LeafletMap;
  hasLayer?(layer: LeafletLayer): boolean;
  on(ev: string, fn: (e: { latlng: { lat: number; lng: number } }) => void): LeafletMap;
  getContainer(): HTMLElement;
  zoomIn(): void;
  zoomOut(): void;
  getZoom(): number;
  fitBounds(b: unknown, opts?: object): void;
}

interface LeafletStatic {
  map(el: HTMLElement, opts?: object): LeafletMap;
  tileLayer(url: string, opts?: object): LeafletLayer;
  layerGroup(): LeafletLayer;
  circle(ll: [number, number], opts?: object): LeafletLayer;
  polyline(ll: [number, number][], opts?: object): LeafletLayer;
  marker(ll: [number, number], opts?: object): LeafletLayer;
  circleMarker(ll: [number, number], opts?: object): LeafletLayer;
  divIcon(opts: object): object;
  latLngBounds(ll: [number, number][]): { pad(p: number): unknown };
}

declare const L: LeafletStatic;
