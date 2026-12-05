{
  "version": "2.0.0",
  "timestamp": "2026-12-04T06:32:11.6886352Z",
  "startPoint": {
    "x": 87.1,
    "y": 134.2,
    "headingDeg": 0.0,
    "name": "",
    "locked": false
  },
  "lines": [
    {
      "kind": "atomic",
      "id": "blue-intakecorner",
      "color": "#ffc516",
      "name": "intake corner",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 131.2,
        "y": 134.2
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-shootcornernear",
      "color": "#56ABA8",
      "name": "shoot corner near",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 107.5,
        "y": 134.2
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-shootcornerfar",
      "color": "#69AACD",
      "name": "shoot corner far",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 107.5,
        "y": 11.5
      },
      "controlPoints": [],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "continueFromPrevious": false,
              "endProgress": 0.1,
              "reversed": false,
              "parameters": {
                "degrees": 0.0
              },
              "interpolationType": "constant",
              "startProgress": 0
            },
            {
              "continueFromPrevious": false,
              "endProgress": 0.4,
              "reversed": false,
              "parameters": {
                "endDeg": 270.0,
                "startDeg": 0.0
              },
              "interpolationType": "linear",
              "startProgress": 0.1
            },
            {
              "continueFromPrevious": false,
              "endProgress": 1,
              "reversed": false,
              "parameters": {
                "degrees": 270.0
              },
              "interpolationType": "constant",
              "startProgress": 0.4
            }
          ]
        }
      }
    },
    {
      "kind": "atomic",
      "id": "blue-intaketopflower",
      "color": "#DAAD6A",
      "name": "intake top flower",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 93.2,
        "y": 14.7
      },
      "controlPoints": [
        {
          "x": 107.5,
          "y": 41.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-shoottopflower",
      "color": "#CB9D87",
      "name": "shoot top flower",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 107.5,
        "y": 11.5
      },
      "controlPoints": [
        {
          "x": 107.5,
          "y": 41.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-intakesideflowerpart1",
      "color": "#6B79BA",
      "name": "intake side flower part 1",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 107.5,
        "y": 93.7
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-intakesideflowerpart2",
      "color": "#D6DABD",
      "name": "intake side flower part 2",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 127.5,
        "y": 93.7
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-shootsideflowerpart1",
      "color": "#957DA5",
      "name": "shoot side flower part 1",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 111.5,
        "y": 93.7
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-shootsideflowerpart2",
      "color": "#78DA56",
      "name": "shoot side flower part 2",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 107.5,
        "y": 11.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-parkApproach",
      "color": "#C698CC",
      "name": "park approach",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 131.5,
        "y": 78.5
      },
      "controlPoints": [
        {
          "x": 107.5,
          "y": 81.5
        },
        {
          "x": 107.5,
          "y": 91.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    },
    {
      "kind": "atomic",
      "id": "blue-parkPush",
      "color": "#9c755f",
      "name": "park push",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "endPoint": {
        "x": 131.5,
        "y": 41.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      }
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "blue-intakecorner"
    },
    {
      "kind": "path",
      "lineId": "blue-shootcornernear"
    },
    {
      "kind": "path",
      "lineId": "blue-shootcornerfar"
    },
    {
      "kind": "path",
      "lineId": "blue-intaketopflower"
    },
    {
      "kind": "path",
      "lineId": "blue-shoottopflower"
    },
    {
      "kind": "path",
      "lineId": "blue-intakesideflowerpart1"
    },
    {
      "kind": "path",
      "lineId": "blue-intakesideflowerpart2"
    },
    {
      "kind": "path",
      "lineId": "blue-shootsideflowerpart1"
    },
    {
      "kind": "path",
      "lineId": "blue-shootsideflowerpart2"
    },
    {
      "kind": "path",
      "lineId": "blue-parkApproach"
    },
    {
      "kind": "path",
      "lineId": "blue-parkPush"
    }
  ],
  "fieldPoints": [],
  "robot": {
    "forwardVelocity": 75,
    "strafeVelocity": 65,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rLength": 14.556940945,
    "rWidth": 16.248031,
    "drivetrainOffsetX": 0,
    "drivetrainOffsetY": 0,
    "safetyMargin": 1,
    "maxAcceleration": 30,
    "maxDeceleration": 30
  },
  "activePaths": []
}
