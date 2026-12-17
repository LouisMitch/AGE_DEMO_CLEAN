using System;
using UnityEngine;
using UnityEngine.Serialization;
using UnityEngine.InputSystem;

namespace Ballistics.Demo
{
    public sealed class PlayerController : MonoBehaviour
    {
        //just a basic player thing
        [Header("Camera")]
        [FormerlySerializedAs("playerCamera")]
        [SerializeField] Camera m_PlayerCamera;
        [FormerlySerializedAs("lookSensitivity")]
        [SerializeField, Min(0f)] float m_LookSensitivity = 0.15f;

        [Header("Movement")]
        [FormerlySerializedAs("moveSpeed")]
        [SerializeField, Min(0f)] float m_MoveSpeed = 5f;
        [FormerlySerializedAs("jumpHeight")]
        [SerializeField, Min(0f)] float m_JumpHeight = 1.2f;
        [FormerlySerializedAs("gravity")]
        [SerializeField, Min(0.01f)] float m_Gravity = 20f;

        [Header("Shooting")]
        [FormerlySerializedAs("shotRange")]
        [SerializeField, Min(0.01f)] float m_ShotRange = 100f;
        [FormerlySerializedAs("shotLayers")]
        [SerializeField] LayerMask m_ShotLayers = ~0;


        public event Action<Ray, RaycastHit> ShotHit;
        public float ShotRange => m_ShotRange;
        public Camera ViewCamera => m_PlayerCamera;

        // Unity move and grounded checks
        CharacterController m_Controller;
        // cam up and down angle
        float m_Pitch;
        // jump and gravity speed
        float m_VerticalSpeed;
        bool m_OwnsCursor;
        CursorLockMode m_PreviousCursorLock;
        bool m_PreviousCursorVisibility;

        // cache the controller and cam on this player
        void Awake()
        {
            m_Controller = GetComponent<CharacterController>();
            if (m_PlayerCamera == null)
            {
                m_PlayerCamera = GetComponentInChildren<Camera>();
            }

            if (m_PlayerCamera != null)
            {
                m_Pitch = Mathf.DeltaAngle(0f, m_PlayerCamera.transform.localEulerAngles.x);
            }
        }

        // capture cursor when the player turns on
        void OnEnable()
        {
            CaptureCursor();
        }

        // release cursor when the player turns off
        void OnDisable()
        {
            ReleaseCursor();
        }

        // let go of cursor when leaving the game window
        void OnApplicationFocus(bool focused)
        {
            if (!focused)
            {
                ReleaseCursor();
            }
        }

        // read look, move and shot input each frame
        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            Mouse mouse = Mouse.current;
            if (keyboard != null && keyboard.escapeKey.wasPressedThisFrame)
            {
                ReleaseCursor();
                return;
            }

            bool clicked = mouse != null && mouse.leftButton.wasPressedThisFrame;
            if (!m_OwnsCursor || Cursor.lockState != CursorLockMode.Locked)
            {
                if (clicked)
                {
                    CaptureCursor();
                }

                return;
            }

            if (mouse != null && m_PlayerCamera != null)
            {
                Vector2 look = mouse.delta.ReadValue() * m_LookSensitivity;
                transform.Rotate(Vector3.up, look.x, Space.World);
                m_Pitch = Mathf.Clamp(m_Pitch - look.y, -89f, 89f);
                m_PlayerCamera.transform.localRotation = Quaternion.Euler(m_Pitch, 0f, 0f);
            }

            Move(keyboard);
            if (clicked && m_PlayerCamera != null)
            {
                Shoot();
            }
        }


        void Move(Keyboard keyboard)
        {
            Vector2 input = Vector2.zero;
            if (keyboard != null)
            {
                input.x = (keyboard.dKey.isPressed ? 1f : 0f) - (keyboard.aKey.isPressed ? 1f : 0f);
                input.y = (keyboard.wKey.isPressed ? 1f : 0f) - (keyboard.sKey.isPressed ? 1f : 0f);
            }
            input = Vector2.ClampMagnitude(input, 1f);
            if (m_Controller.isGrounded)
            {
                if (m_VerticalSpeed < 0f)
                {
                    m_VerticalSpeed = -2f;
                }

                if (keyboard != null && keyboard.spaceKey.wasPressedThisFrame)
                {
                    m_VerticalSpeed = Mathf.Sqrt(2f * m_Gravity * m_JumpHeight);
                }
            }
            m_VerticalSpeed -= m_Gravity * Time.deltaTime;

            Vector3 horizontal = (transform.right * input.x + transform.forward * input.y) * m_MoveSpeed;
            // reset upward vel if the player hits a ceiling
            CollisionFlags collisions = m_Controller.Move((horizontal + Vector3.up * m_VerticalSpeed) * Time.deltaTime);
            if ((collisions & CollisionFlags.Above) != 0 && m_VerticalSpeed > 0f)
            {
                m_VerticalSpeed = 0f;
            }
        }

        // raycast along the cam dir and send the hit
        void Shoot()
        {
            Ray ray = new Ray(m_PlayerCamera.transform.position, m_PlayerCamera.transform.forward);
            if (Physics.Raycast(ray, out RaycastHit hit, m_ShotRange, m_ShotLayers, QueryTriggerInteraction.Ignore))
            {
                ShotHit?.Invoke(ray, hit);
            }
        }

        // lock cursor and keep the old settings
        void CaptureCursor()
        {
            if (!m_OwnsCursor)
            {
                m_PreviousCursorLock = Cursor.lockState;
                m_PreviousCursorVisibility = Cursor.visible;
                m_OwnsCursor = true;
            }
            Cursor.lockState = CursorLockMode.Locked;
            Cursor.visible = false;
        }

        // restore cursor settings from before capture
        void ReleaseCursor()
        {
            if (!m_OwnsCursor)
            {
                return;
            }

            Cursor.lockState = m_PreviousCursorLock;
            Cursor.visible = m_PreviousCursorVisibility;
            m_OwnsCursor = false;
        }
    }
}
