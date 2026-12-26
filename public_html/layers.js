// -*- mode: javascript; indent-tabs-mode: nil; c-basic-offset: 8 -*-
// Modified for dump1090-sdrplay-enhanced on 2026-12-25 (AI-assisted development, maintained by Dipfun). See README.md and LICENSE.
"use strict";

// Base layers configuration (free HTTPS tile sources requiring no API key)

function createBaseLayers() {
        var layers = [];

        var world = [];
        var us = [];

        world.push(new ol.layer.Tile({
                source: new ol.source.OSM(),
                name: 'osm',
                title: 'OpenStreetMap',
                type: 'base',
        }));

        world.push(new ol.layer.Tile({
                source: new ol.source.XYZ({
                        url: 'https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Dark_Gray_Base/MapServer/tile/{z}/{y}/{x}',
                        attributions: 'Tiles &copy; Esri &mdash; Esri, DeLorme, NAVTEQ'
                }),
                name: 'esri_dark_gray',
                title: 'Radar Dark (Esri)',
                type: 'base',
        }));

        world.push(new ol.layer.Tile({
                source: new ol.source.XYZ({
                        url: 'https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Light_Gray_Base/MapServer/tile/{z}/{y}/{x}',
                        attributions: 'Tiles &copy; Esri &mdash; Esri, DeLorme, NAVTEQ'
                }),
                name: 'esri_light_gray',
                title: 'Light Gray (Esri)',
                type: 'base',
        }));

        world.push(new ol.layer.Tile({
                source: new ol.source.XYZ({
                        url: 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
                        attributions: 'Tiles &copy; Esri'
                }),
                name: 'esri_satellite',
                title: 'Satellite (Esri)',
                type: 'base',
        }));

        world.push(new ol.layer.Tile({
                source: new ol.source.XYZ({
                        url: 'https://{a-c}.tile.opentopomap.org/{z}/{x}/{y}.png',
                        attributions: 'Map data: &copy; <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener noreferrer">OpenStreetMap</a>, SRTM | Map style: &copy; <a href="https://opentopomap.org" target="_blank" rel="noopener noreferrer">OpenTopoMap</a>'
                }),
                name: 'opentopomap',
                title: 'OpenTopoMap',
                type: 'base',
        }));

        if (typeof BingMapsAPIKey !== 'undefined' && BingMapsAPIKey) {
                world.push(new ol.layer.Tile({
                        source: new ol.source.BingMaps({
                                key: BingMapsAPIKey,
                                imagerySet: 'Aerial'
                        }),
                        name: 'bing_aerial',
                        title: 'Bing Aerial',
                        type: 'base',
                }));
                world.push(new ol.layer.Tile({
                        source: new ol.source.BingMaps({
                                key: BingMapsAPIKey,
                                imagerySet: 'Road'
                        }),
                        name: 'bing_roads',
                        title: 'Bing Roads',
                        type: 'base',
                }));
        }

        var nexrad = new ol.layer.Tile({
                name: 'nexrad',
                title: 'NEXRAD Weather (US)',
                type: 'overlay',
                opacity: 0.5,
                visible: false
        });
        us.push(nexrad);

        var refreshNexrad = function() {
                // re-build the source to force a refresh of the nexrad tiles
                var now = new Date().getTime();
                nexrad.setSource(new ol.source.XYZ({
                        url : 'https://mesonet{1-3}.agron.iastate.edu/cache/tile.py/1.0.0/nexrad-n0q-900913/{z}/{x}/{y}.png?_=' + now,
                        attributions: 'NEXRAD courtesy of <a href="https://mesonet.agron.iastate.edu/" target="_blank" rel="noopener noreferrer">IEM</a>'
                }));
        };

        refreshNexrad();
        window.setInterval(refreshNexrad, 5 * 60000);

        if (world.length > 0) {
                layers.push(new ol.layer.Group({
                        name: 'world',
                        title: 'Worldwide',
                        layers: world
                }));
        }

        if (us.length > 0) {
                layers.push(new ol.layer.Group({
                        name: 'us',
                        title: 'US Weather',
                        layers: us
                }));
        }

        return layers;
}
